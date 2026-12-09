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
import ghidra.program.model.listing.FlowOverride;
import ghidra.program.model.listing.Function;
import ghidra.program.model.listing.FunctionIterator;
import ghidra.program.model.listing.FunctionManager;
import ghidra.program.model.listing.Instruction;
import ghidra.program.model.listing.InstructionIterator;
import ghidra.program.model.listing.Listing;
import ghidra.program.model.mem.Memory;
import ghidra.program.model.mem.MemoryBlock;
import ghidra.program.model.pcode.JumpTable;
import ghidra.program.model.reloc.RelocationTable;
import ghidra.program.model.symbol.RefType;
import ghidra.program.model.symbol.Reference;
import ghidra.program.model.symbol.ReferenceIterator;
import ghidra.program.model.symbol.ReferenceManager;
import ghidra.program.model.symbol.SourceType;

public class SeedVtables extends GhidraScript {

    private boolean isInExecBlock(Address addr) {
        MemoryBlock blk = currentProgram.getMemory().getBlock(addr);
        return blk != null && blk.isExecute() && blk.isInitialized();
    }

    private boolean isKnownReturningName(String name) {
        if (name == null) {
            return false;
        }
        return name.equals("operator_delete")
                || name.equals("operator_delete[]")
                || name.equals("??3@YAXPAX@Z")
                || name.equals("??_V@YAXPAX@Z")
                || name.equals("free");
    }

    private boolean bodyHasReturn(Function fn, Listing listing) {
        if (fn.isExternal() || fn.isThunk()) {
            return false;
        }
        InstructionIterator iit = listing.getInstructions(fn.getBody(), true);
        while (iit.hasNext()) {
            Instruction ins = iit.next();
            if (ins.getFlowType().isTerminal() && !ins.getFlowType().isJump()) {
                String mnem = ins.getMnemonicString().toUpperCase();
                if (mnem.startsWith("RET")) {
                    return true;
                }
            }
        }
        return false;
    }

    private boolean isKnownNoReturnName(String name) {
        if (name == null) {
            return false;
        }
        String n = name.toLowerCase();
        return n.contains("invoke_watson")
                || n.contains("report_gsfailure")
                || n.contains("cxxthrowexception")
                || n.contains("xbad_alloc")
                || n.equals("exit")
                || n.equals("_exit")
                || n.equals("__exit")
                || n.equals("quick_exit")
                || n.equals("abort")
                || n.equals("_abort")
                || n.equals("terminate")
                || n.equals("longjmp")
                || n.equals("_longjmp")
                || n.contains("exitprocess")
                || n.contains("terminateprocess")
                || n.contains("fatalexit");
    }

    private boolean isFalseNoReturn(Function fn, Listing listing) {
        if (isKnownNoReturnName(fn.getName())) {
            return false;
        }
        if (isKnownReturningName(fn.getName())) {
            return true;
        }
        if (fn.isThunk()) {
            Function target = fn.getThunkedFunction(true);
            if (target != null) {
                if (isKnownNoReturnName(target.getName())) {
                    return false;
                }
                if (isKnownReturningName(target.getName()) || !target.hasNoReturn()) {
                    return true;
                }
            }
        }
        return bodyHasReturn(fn, listing);
    }

    /**
     * Clear Ghidra's false-positive Non-Returning Function flags (e.g. MSVCR71::operator_delete
     * and Warthog log wrappers ending in RET) and repair truncated caller function bodies.
     */
    private int repairFalseNoReturn(FunctionManager fm, Listing listing, AutoAnalysisManager mgr) throws Exception {
        ReferenceManager refMgr = currentProgram.getReferenceManager();
        setAnalysisOption(currentProgram, "Non-Returning Functions - Discovered", "false");
        int totalCleared = 0;
        int totalCallersFixed = 0;

        for (int pass = 0; pass < 4 && !monitor.isCancelled(); pass++) {
            List<Address> clearedTargets = new ArrayList<>();
            Set<Address> seenTargets = new HashSet<>();

            // Check external functions first and also collect their RAM thunks before clearing.
            FunctionIterator extIt = fm.getExternalFunctions();
            while (extIt.hasNext() && !monitor.isCancelled()) {
                Function extFn = extIt.next();
                if (extFn.hasNoReturn() && isKnownReturningName(extFn.getName())) {
                    println(String.format("SeedVtables: clearing false NoReturn on external %s", extFn.getName()));
                    Address[] thunks = extFn.getFunctionThunkAddresses(true);
                    if (thunks != null) {
                        for (Address thunkAddr : thunks) {
                            if (seenTargets.add(thunkAddr)) {
                                clearedTargets.add(thunkAddr);
                            }
                        }
                    }
                    extFn.setNoReturn(false);
                    if (seenTargets.add(extFn.getEntryPoint())) {
                        clearedTargets.add(extFn.getEntryPoint());
                    }
                }
            }

            FunctionIterator fit = fm.getFunctions(true);
            while (fit.hasNext() && !monitor.isCancelled()) {
                Function fn = fit.next();
                if (!fn.hasNoReturn()) {
                    continue;
                }
                if (isFalseNoReturn(fn, listing)) {
                    println(String.format(
                            "SeedVtables: clearing false NoReturn on %s (%s, thunk=%b)",
                            fn.getEntryPoint(), fn.getName(), fn.isThunk()));
                    fn.setNoReturn(false);
                    if (fn.isThunk()) {
                        Function target = fn.getThunkedFunction(true);
                        if (target != null && target.hasNoReturn() && isKnownReturningName(target.getName())) {
                            target.setNoReturn(false);
                        }
                    }
                    if (seenTargets.add(fn.getEntryPoint())) {
                        clearedTargets.add(fn.getEntryPoint());
                    }
                }
            }

            if (clearedTargets.isEmpty()) {
                break;
            }
            totalCleared += clearedTargets.size();

            Set<Address> callersToFix = new HashSet<>();
            for (Address targetAddr : clearedTargets) {
                ReferenceIterator rit = refMgr.getReferencesTo(targetAddr);
                while (rit.hasNext() && !monitor.isCancelled()) {
                    Reference ref = rit.next();
                    if (!ref.getReferenceType().isCall()) {
                        continue;
                    }
                    Address fromAddr = ref.getFromAddress();
                    Instruction callInsn = listing.getInstructionAt(fromAddr);
                    if (callInsn == null) {
                        continue;
                    }
                    if (callInsn.getFlowOverride() == FlowOverride.CALL_RETURN) {
                        callInsn.setFlowOverride(FlowOverride.NONE);
                    }
                    if (callInsn.isFallThroughOverridden()) {
                        callInsn.clearFallThroughOverride();
                    }
                    Address ft = callInsn.getDefaultFallThrough();
                    if (ft != null && isInExecBlock(ft) && fm.getFunctionAt(ft) == null) {
                        int firstByte = currentProgram.getMemory().getByte(ft) & 0xFF;
                        if (firstByte != 0xCC) {
                            if (listing.getInstructionAt(ft) == null) {
                                DisassembleCommand dis = new DisassembleCommand(ft, null, true);
                                dis.applyTo(currentProgram, monitor);
                            }
                        }
                    }
                    Function callerFn = fm.getFunctionContaining(fromAddr);
                    if (callerFn != null) {
                        callersToFix.add(callerFn.getEntryPoint());
                    }
                }
            }

            for (Address callerEntry : callersToFix) {
                if (monitor.isCancelled()) {
                    break;
                }
                Function callerFn = fm.getFunctionAt(callerEntry);
                if (callerFn != null && CreateFunctionCmd.fixupFunctionBody(currentProgram, callerFn, monitor)) {
                    totalCallersFixed++;
                }
            }

            mgr.startAnalysis(monitor);
        }

        // Log remaining NoReturn functions for deterministic auditability.
        int remainingNoRet = 0;
        FunctionIterator fit = fm.getFunctions(true);
        while (fit.hasNext()) {
            Function fn = fit.next();
            if (fn.hasNoReturn()) {
                remainingNoRet++;
                println(String.format("SeedVtables: kept NoReturn %s (%s)", fn.getEntryPoint(), fn.getName()));
            }
        }
        println(String.format(
                "SeedVtables: false-NoReturn repair cleared=%d callers_fixed=%d remaining_noreturn=%d",
                totalCleared, totalCallersFixed, remainingNoRet));
        return totalCleared;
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

    private static class SwitchCandidate {
        final Address fnEntry;
        final Address jmpAddr;
        final long tblVa;

        SwitchCandidate(Address fnEntry, Address jmpAddr, long tblVa) {
            this.fnEntry = fnEntry;
            this.jmpAddr = jmpAddr;
            this.tblVa = tblVa;
        }
    }

    /**
     * Resolve 32-bit x86 inline `.text` switch jump tables (`jmp dword ptr [4*reg + disp32]`,
     * opcode `FF 24 <sib> <disp32>` with `(sib & 0xC7) == 0x85`) whose entries are verified PE
     * `.reloc` pointers, adding `COMPUTED_JUMP` refs, `JumpTable` overrides for clean decompiler
     * C output, and expanding the owning function's body so hidden case callees become reachable.
     */
    private int[] resolveRelocSwitchTables(FunctionManager fm, Listing listing, AddressSpace ram) throws Exception {
        if (currentProgram.getDefaultPointerSize() != 4) {
            return new int[] { 0, 0 };
        }
        RelocationTable relocTab = currentProgram.getRelocationTable();
        if (relocTab == null || relocTab.getSize() == 0) {
            return new int[] { 0, 0 };
        }
        Memory mem = currentProgram.getMemory();
        ReferenceManager refMgr = currentProgram.getReferenceManager();

        Set<Long> allTableBases = new HashSet<>();
        List<SwitchCandidate> candidates = new ArrayList<>();
        FunctionIterator fit = fm.getFunctions(true);
        while (fit.hasNext() && !monitor.isCancelled()) {
            Function fn = fit.next();
            if (fn.isExternal()) {
                continue;
            }
            InstructionIterator iit = listing.getInstructions(fn.getBody(), true);
            while (iit.hasNext()) {
                Instruction ins = iit.next();
                if (!"JMP".equals(ins.getMnemonicString()) || ins.getLength() != 7) {
                    continue;
                }
                byte[] b = ins.getBytes();
                if ((b[0] & 0xFF) != 0xFF || (b[1] & 0xFF) != 0x24 || ((b[2] & 0xC7) != 0x85)) {
                    continue;
                }
                long tblVa = ((long) (b[3] & 0xFF))
                        | (((long) (b[4] & 0xFF)) << 8)
                        | (((long) (b[5] & 0xFF)) << 16)
                        | (((long) (b[6] & 0xFF)) << 24);
                Address tblAddr = ram.getAddress(tblVa);
                if (isInExecBlock(tblAddr) && relocTab.hasRelocation(tblAddr)) {
                    allTableBases.add(tblVa);
                    candidates.add(new SwitchCandidate(fn.getEntryPoint(), ins.getAddress(), tblVa));
                }
            }
        }

        int switchesResolved = 0;
        int targetsAdded = 0;
        Set<Address> fnsToFixup = new HashSet<>();

        for (SwitchCandidate cand : candidates) {
            if (monitor.isCancelled()) {
                break;
            }
            Function fn = fm.getFunctionAt(cand.fnEntry);
            if (fn == null) {
                continue;
            }
            long fnEntryOff = cand.fnEntry.getOffset();
            long maxBound = Math.max(cand.tblVa, cand.jmpAddr.getOffset()) + 0x4000L;

            ArrayList<Address> validTargets = new ArrayList<>();
            Set<Address> seenTargets = new HashSet<>();
            boolean hasUncoveredOrMissingRef = false;

            Set<Address> existingRefs = new HashSet<>();
            for (Reference r : refMgr.getReferencesFrom(cand.jmpAddr)) {
                if (r.getReferenceType().isJump()) {
                    existingRefs.add(r.getToAddress());
                }
            }

            long curVa = cand.tblVa;
            for (int i = 0; i < 256; i++, curVa += 4L) {
                if (i > 0 && allTableBases.contains(curVa)) {
                    break;
                }
                Address curAddr = ram.getAddress(curVa);
                if (!isInExecBlock(curAddr) || !relocTab.hasRelocation(curAddr)) {
                    break;
                }
                long targetVa;
                try {
                    targetVa = Integer.toUnsignedLong(mem.getInt(curAddr));
                } catch (Exception e) {
                    break;
                }
                Address targetAddr = ram.getAddress(targetVa);
                if (!isInExecBlock(targetAddr) || targetVa < fnEntryOff || targetVa > maxBound) {
                    break;
                }
                // Never jump into another function's entry or body.
                if (fm.getFunctionAt(targetAddr) != null) {
                    break;
                }
                Function owner = fm.getFunctionContaining(targetAddr);
                if (owner != null && !owner.getEntryPoint().equals(cand.fnEntry)) {
                    break;
                }
                if (seenTargets.add(targetAddr)) {
                    validTargets.add(targetAddr);
                    if (!fn.getBody().contains(targetAddr) || !existingRefs.contains(targetAddr)) {
                        hasUncoveredOrMissingRef = true;
                    }
                }
            }

            if (validTargets.size() < 2 || !hasUncoveredOrMissingRef) {
                continue;
            }

            for (Address targetAddr : validTargets) {
                if (!existingRefs.contains(targetAddr)) {
                    refMgr.addMemoryReference(cand.jmpAddr, targetAddr, RefType.COMPUTED_JUMP, SourceType.ANALYSIS, 0);
                    targetsAdded++;
                }
                if (listing.getInstructionAt(targetAddr) == null) {
                    DisassembleCommand dis = new DisassembleCommand(targetAddr, null, true);
                    dis.applyTo(currentProgram, monitor);
                }
            }
            try {
                JumpTable jt = new JumpTable(cand.jmpAddr, validTargets, true, 0);
                jt.writeOverride(fn);
            } catch (Exception e) {
                println("SeedVtables: JumpTable.writeOverride skipped at " + cand.jmpAddr + ": " + e.getMessage());
            }
            fnsToFixup.add(cand.fnEntry);
            switchesResolved++;
        }

        for (Address fnEntry : fnsToFixup) {
            if (monitor.isCancelled()) {
                break;
            }
            Function fn = fm.getFunctionAt(fnEntry);
            if (fn != null) {
                CreateFunctionCmd.fixupFunctionBody(currentProgram, fn, monitor);
            }
        }
        return new int[] { switchesResolved, targetsAdded };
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
        AutoAnalysisManager mgr = AutoAnalysisManager.getAnalysisManager(currentProgram);

        repairFalseNoReturn(fm, listing, mgr);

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
        mgr.startAnalysis(monitor);

        // Fixed-point pass: resolve inline `.text` .reloc-verified switch tables AND seed direct
        // CALL targets reached from newly-created functions or newly-recovered switch case blocks.
        int totalTransitive = 0;
        int totalSwitches = 0;
        int totalSwitchTargets = 0;
        for (int round = 0; round < 6 && !monitor.isCancelled(); round++) {
            int[] sw = resolveRelocSwitchTables(fm, listing, ram);
            totalSwitches += sw[0];
            totalSwitchTargets += sw[1];
            if (sw[0] > 0) {
                mgr.startAnalysis(monitor);
            }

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
            int added = nextWave.isEmpty() ? 0 : seedAddresses(nextWave, fm);
            totalTransitive += added;
            if (sw[0] == 0 && added == 0) {
                break;
            }
            if (added > 0) {
                mgr.startAnalysis(monitor);
            }
        }

        int afterCount = fm.getFunctionCount();
        println(String.format(
                "SeedVtables: input=%d seeded=%d switches=%d switch_targets=%d transitive=%d functions=%d->%d (+%d)",
                initialSeeds.size(), seeded, totalSwitches, totalSwitchTargets, totalTransitive,
                beforeCount, afterCount, afterCount - beforeCount));
    }
}
