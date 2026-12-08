// Headless Ghidra post-script: seed unanalyzed vtable-only virtual methods (and any caller-supplied
// function entry VAs) that default PE auto-analysis missed, then run incremental follow-on analysis
// so transitive callees, call edges, and string xrefs are exported cleanly by ExportGraph.java.
// Read-only with respect to the input binary; mutates only the in-memory/temporary Ghidra program.
//@category Analysis

import java.io.BufferedReader;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

import ghidra.app.cmd.disassemble.DisassembleCommand;
import ghidra.app.cmd.function.CreateFunctionCmd;
import ghidra.app.plugin.core.analysis.AutoAnalysisManager;
import ghidra.app.script.GhidraScript;
import ghidra.program.model.address.Address;
import ghidra.program.model.address.AddressSpace;
import ghidra.program.model.listing.Function;
import ghidra.program.model.listing.FunctionIterator;
import ghidra.program.model.listing.FunctionManager;
import ghidra.program.model.listing.Instruction;
import ghidra.program.model.listing.InstructionIterator;
import ghidra.program.model.listing.Listing;
import ghidra.program.model.mem.MemoryBlock;
import ghidra.program.model.symbol.Reference;

public class SeedVtables extends GhidraScript {

    private boolean isInExecBlock(Address addr) {
        MemoryBlock blk = currentProgram.getMemory().getBlock(addr);
        return blk != null && blk.isExecute() && blk.isInitialized();
    }

    private int seedAddresses(List<Address> targets, FunctionManager fm) {
        int created = 0;
        for (Address addr : targets) {
            if (monitor.isCancelled()) {
                break;
            }
            if (!isInExecBlock(addr)) {
                continue;
            }
            if (fm.getFunctionAt(addr) != null) {
                continue;
            }
            if (fm.getFunctionContaining(addr) != null) {
                // Never split an existing function body.
                continue;
            }
            if (currentProgram.getListing().getInstructionAt(addr) == null) {
                DisassembleCommand dis = new DisassembleCommand(addr, null, true);
                dis.applyTo(currentProgram, monitor);
            }
            if (currentProgram.getListing().getInstructionAt(addr) == null) {
                continue;
            }
            CreateFunctionCmd cmd = new CreateFunctionCmd(addr);
            if (cmd.applyTo(currentProgram, monitor) && fm.getFunctionAt(addr) != null) {
                created++;
            }
        }
        return created;
    }

    @Override
    protected void run() throws Exception {
        String[] args = getScriptArgs();
        if (args.length < 1) {
            throw new IllegalArgumentException("Usage: -postScript SeedVtables.java <seed_vas.txt>");
        }
        String seedPath = args[0];
        AddressSpace ram = currentProgram.getAddressFactory().getDefaultAddressSpace();
        FunctionManager fm = currentProgram.getFunctionManager();
        Listing listing = currentProgram.getListing();

        List<Address> initialSeeds = new ArrayList<>();
        Set<Long> seen = new HashSet<>();
        try (BufferedReader br = Files.newBufferedReader(Paths.get(seedPath), StandardCharsets.UTF_8)) {
            String line;
            while ((line = br.readLine()) != null) {
                String s = line.trim();
                if (s.isEmpty() || s.startsWith("#")) {
                    continue;
                }
                int sp = s.indexOf(' ');
                if (sp > 0) {
                    s = s.substring(0, sp).trim();
                }
                long va = s.startsWith("0x") || s.startsWith("0X")
                        ? Long.parseUnsignedLong(s.substring(2), 16)
                        : Long.parseUnsignedLong(s);
                if (seen.add(va)) {
                    initialSeeds.add(ram.getAddress(va));
                }
            }
        }

        int beforeCount = fm.getFunctionCount();
        int seeded = seedAddresses(initialSeeds, fm);
        AutoAnalysisManager mgr = AutoAnalysisManager.getAnalysisManager(currentProgram);
        mgr.startAnalysis(monitor);

        // Fixed-point pass: seed direct CALL targets reached from newly-created functions
        // that auto-analysis disassembled or referenced but did not yet turn into functions.
        int totalTransitive = 0;
        for (int round = 0; round < 5 && !monitor.isCancelled(); round++) {
            List<Address> nextWave = new ArrayList<>();
            Set<Long> waveSeen = new HashSet<>();
            FunctionIterator fit = fm.getFunctions(true);
            while (fit.hasNext() && !monitor.isCancelled()) {
                Function fn = fit.next();
                if (fn.isExternal()) {
                    continue;
                }
                InstructionIterator iit = listing.getInstructions(fn.getBody(), true);
                while (iit.hasNext()) {
                    Instruction ins = iit.next();
                    for (Reference ref : ins.getReferencesFrom()) {
                        if (!ref.getReferenceType().isCall()) {
                            continue;
                        }
                        Address to = ref.getToAddress();
                        if (!to.isMemoryAddress() || !isInExecBlock(to)) {
                            continue;
                        }
                        if (fm.getFunctionContaining(to) == null && waveSeen.add(to.getOffset())) {
                            nextWave.add(to);
                        }
                    }
                }
            }
            if (nextWave.isEmpty()) {
                break;
            }
            int added = seedAddresses(nextWave, fm);
            totalTransitive += added;
            if (added == 0) {
                break;
            }
            mgr.startAnalysis(monitor);
        }

        int afterCount = fm.getFunctionCount();
        println(String.format(
                "SeedVtables: input=%d seeded=%d transitive=%d functions=%d->%d (+%d)",
                initialSeeds.size(), seeded, totalTransitive, beforeCount, afterCount, afterCount - beforeCount));
    }
}
