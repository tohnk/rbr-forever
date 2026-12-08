// Headless Ghidra script: export full function inventory, call graph, string/import/vtable xrefs,
// and non-default symbols (FID, RTTI, vftables) to a standalone JSON file.
// Read-only with respect to the input binary; writes only to the explicit output path argument.
//@category Analysis

import java.io.BufferedWriter;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import java.nio.file.AtomicMoveNotSupportedException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.nio.file.StandardCopyOption;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Map;
import java.util.Set;

import ghidra.app.script.GhidraScript;
import ghidra.framework.Application;
import ghidra.util.exception.CancelledException;
import ghidra.program.model.address.Address;
import ghidra.program.model.address.AddressIterator;
import ghidra.program.model.address.AddressRange;
import ghidra.program.model.address.AddressRangeIterator;
import ghidra.program.model.address.AddressSetView;
import ghidra.program.model.listing.Data;
import ghidra.program.model.listing.DataIterator;
import ghidra.program.model.listing.Function;
import ghidra.program.model.listing.FunctionIterator;
import ghidra.program.model.listing.FunctionManager;
import ghidra.program.model.listing.Instruction;
import ghidra.program.model.listing.InstructionIterator;
import ghidra.program.model.listing.Listing;
import ghidra.program.model.mem.MemoryBlock;
import ghidra.program.model.symbol.ExternalLocation;
import ghidra.program.model.symbol.FlowType;
import ghidra.program.model.symbol.RefType;
import ghidra.program.model.symbol.Reference;
import ghidra.program.model.symbol.ReferenceIterator;
import ghidra.program.model.symbol.ReferenceManager;
import ghidra.program.model.symbol.Symbol;
import ghidra.program.model.symbol.SymbolIterator;
import ghidra.program.model.symbol.SymbolTable;

public class ExportGraph extends GhidraScript {

    private static String js(String s) {
        if (s == null) {
            return "null";
        }
        StringBuilder sb = new StringBuilder(s.length() + 16);
        sb.append('"');
        for (int i = 0; i < s.length(); i++) {
            char c = s.charAt(i);
            switch (c) {
                case '"':  sb.append("\\\""); break;
                case '\\': sb.append("\\\\"); break;
                case '\b': sb.append("\\b"); break;
                case '\f': sb.append("\\f"); break;
                case '\n': sb.append("\\n"); break;
                case '\r': sb.append("\\r"); break;
                case '\t': sb.append("\\t"); break;
                default:
                    if (c < 0x20 || c == 0x7f) {
                        sb.append(String.format("\\u%04x", (int) c));
                    } else {
                        sb.append(c);
                    }
            }
        }
        sb.append('"');
        return sb.toString();
    }

    private static String trunc(String s, int maxLen) {
        if (s == null) return "";
        if (s.length() <= maxLen) return s;
        return s.substring(0, maxLen);
    }

    @Override
    protected void run() throws Exception {
        String[] args = getScriptArgs();
        if (args.length < 1) {
            throw new IllegalArgumentException("Usage: -postScript ExportGraph.java <output.json>");
        }
        String outPath = args[0];

        Listing listing = currentProgram.getListing();
        FunctionManager fm = currentProgram.getFunctionManager();
        SymbolTable symTab = currentProgram.getSymbolTable();
        ReferenceManager refMgr = currentProgram.getReferenceManager();

        // 1. Pre-index all defined string data by start address for O(1) lookup.
        Map<Address, String> stringMap = new HashMap<>();
        DataIterator dit = listing.getDefinedData(true);
        while (dit.hasNext() && !monitor.isCancelled()) {
            Data d = dit.next();
            if (d.hasStringValue()) {
                Object val = d.getValue();
                String s = (val != null) ? val.toString() : d.getDefaultValueRepresentation();
                if (s != null && !s.isEmpty()) {
                    stringMap.put(d.getAddress(), trunc(s, 240));
                }
            }
        }
        if (monitor.isCancelled()) {
            throw new CancelledException("ExportGraph cancelled before write");
        }

        Path outFile = Paths.get(outPath).toAbsolutePath().normalize();
        Path parentDir = outFile.getParent();
        if (parentDir != null) {
            Files.createDirectories(parentDir);
        }
        Path tmpFile = Files.createTempFile(parentDir != null ? parentDir : Paths.get(".").toAbsolutePath(), ".export_graph_", ".tmp");
        try {
            try (BufferedWriter w = new BufferedWriter(
                    new OutputStreamWriter(Files.newOutputStream(tmpFile), StandardCharsets.UTF_8), 1 << 20)) {

            w.write("{\n");
            w.write("  \"program\": {\n");
            w.write("    \"name\": " + js(currentProgram.getName()) + ",\n");
            w.write("    \"ghidra_version\": " + js(Application.getApplicationVersion()) + ",\n");
            w.write("    \"language_id\": " + js(currentProgram.getLanguageID().toString()) + ",\n");
            w.write("    \"image_base\": " + currentProgram.getImageBase().getOffset() + ",\n");
            w.write("    \"sha256\": " + js(currentProgram.getExecutableSHA256()) + ",\n");
            w.write("    \"executable_path\": " + js(currentProgram.getExecutablePath()) + "\n");
            w.write("  },\n");

            // 1b. Entry points (PE entry / DllMain / PE exports)
            w.write("  \"entry_points\": [\n");
            boolean firstEp = true;
            AddressIterator epit = symTab.getExternalEntryPointIterator();
            while (epit.hasNext()) {
                Address ep = epit.next();
                if (!ep.isMemoryAddress()) continue;
                Symbol epsym = symTab.getPrimarySymbol(ep);
                if (!firstEp) w.write(",\n");
                firstEp = false;
                w.write("    {\"va\":" + ep.getOffset() + ",\"name\":" + js(epsym != null ? epsym.getName() : "") + "}");
            }
            w.write("\n  ],\n");

            // 2. Segments / Memory Blocks
            w.write("  \"segments\": [\n");
            MemoryBlock[] blocks = currentProgram.getMemory().getBlocks();
            boolean first = true;
            for (MemoryBlock b : blocks) {
                if (!first) w.write(",\n");
                first = false;
                w.write("    {"
                    + "\"name\":" + js(b.getName())
                    + ",\"start\":" + b.getStart().getOffset()
                    + ",\"end\":" + (b.getEnd().getOffset() + 1L)
                    + ",\"size\":" + b.getSize()
                    + ",\"r\":" + (b.isRead() ? 1 : 0)
                    + ",\"w\":" + (b.isWrite() ? 1 : 0)
                    + ",\"x\":" + (b.isExecute() ? 1 : 0)
                    + ",\"init\":" + (b.isInitialized() ? 1 : 0)
                    + "}");
            }
            w.write("\n  ],\n");

            // 3. Defined Strings
            w.write("  \"strings\": [\n");
            first = true;
            for (Map.Entry<Address, String> e : stringMap.entrySet()) {
                if (!first) w.write(",\n");
                first = false;
                w.write("    {\"va\":" + e.getKey().getOffset() + ",\"value\":" + js(e.getValue()) + "}");
            }
            w.write("\n  ],\n");

            // 4. Non-default Symbols (RTTI, vftables, FID labels, external imports, named globals)
            w.write("  \"symbols\": [\n");
            first = true;
            SymbolIterator sit = symTab.getAllSymbols(true);
            while (sit.hasNext() && !monitor.isCancelled()) {
                Symbol sym = sit.next();
                String src = sym.getSource().toString();
                if ("DEFAULT".equals(src)) {
                    continue;
                }
                Address addr = sym.getAddress();
                String space = addr.isExternalAddress() ? "external" : addr.getAddressSpace().getName();
                String ns = sym.getParentNamespace() != null ? sym.getParentNamespace().getName(true) : "";
                if (!first) w.write(",\n");
                first = false;
                w.write("    {"
                    + "\"va\":" + addr.getOffset()
                    + ",\"space\":" + js(space)
                    + ",\"name\":" + js(sym.getName())
                    + ",\"namespace\":" + js(ns)
                    + ",\"type\":" + js(sym.getSymbolType().toString())
                    + ",\"source\":" + js(src)
                    + ",\"primary\":" + (sym.isPrimary() ? 1 : 0)
                    + "}");
            }
            w.write("\n  ],\n");

            // 5. Functions + outgoing instruction-level call/data/string/symbol xrefs
            // We write functions first and accumulate edges to write next so memory stays modest.
            w.write("  \"functions\": [\n");
            first = true;
            FunctionIterator fit = fm.getFunctions(true);
            while (fit.hasNext() && !monitor.isCancelled()) {
                Function fn = fit.next();
                Address entry = fn.getEntryPoint();
                boolean isExt = fn.isExternal();
                String space = isExt ? "external" : entry.getAddressSpace().getName();
                String ns = fn.getParentNamespace() != null ? fn.getParentNamespace().getName(true) : "";
                String src = fn.getSymbol().getSource().toString();
                boolean isThunk = fn.isThunk();
                long thunkTargetVa = -1L;
                String thunkTargetName = null;
                String thunkTargetNs = null;
                boolean thunkTargetExt = false;
                if (isThunk) {
                    Function tf = fn.getThunkedFunction(true);
                    if (tf != null) {
                        thunkTargetVa = tf.getEntryPoint().getOffset();
                        thunkTargetName = tf.getName();
                        thunkTargetNs = tf.getParentNamespace() != null ? tf.getParentNamespace().getName(true) : "";
                        thunkTargetExt = tf.isExternal();
                    }
                }
                long bodyBytes = 0L;
                int bodyRanges = 0;
                int insnCount = 0;
                int indirectCalls = 0;
                StringBuilder rangesJson = new StringBuilder("[");
                if (!isExt) {
                    AddressSetView body = fn.getBody();
                    bodyBytes = body.getNumAddresses();
                    bodyRanges = body.getNumAddressRanges();
                    AddressRangeIterator rit = body.getAddressRanges(true);
                    boolean firstRange = true;
                    while (rit.hasNext()) {
                        AddressRange rng = rit.next();
                        if (!firstRange) rangesJson.append(",");
                        firstRange = false;
                        long rStart = rng.getMinAddress().getOffset();
                        long rEndExcl = rng.getMaxAddress().getOffset() + 1L;
                        rangesJson.append("[").append(rStart).append(",").append(rEndExcl).append("]");
                    }
                    InstructionIterator iit = listing.getInstructions(body, true);
                    while (iit.hasNext()) {
                        Instruction ins = iit.next();
                        insnCount++;
                        FlowType ft = ins.getFlowType();
                        if (ft.isCall() && ft.isComputed()) {
                            indirectCalls++;
                        }
                    }
                }
                rangesJson.append("]");
                if (!first) w.write(",\n");
                first = false;
                w.write("    {"
                    + "\"va\":" + entry.getOffset()
                    + ",\"space\":" + js(space)
                    + ",\"name\":" + js(fn.getName())
                    + ",\"namespace\":" + js(ns)
                    + ",\"source\":" + js(src)
                    + ",\"is_thunk\":" + (isThunk ? 1 : 0)
                    + ",\"thunk_target_va\":" + thunkTargetVa
                    + ",\"thunk_target_ext\":" + (thunkTargetExt ? 1 : 0)
                    + ",\"thunk_target_name\":" + js(thunkTargetName)
                    + ",\"thunk_target_ns\":" + js(thunkTargetNs)
                    + ",\"is_external\":" + (isExt ? 1 : 0)
                    + ",\"cc\":" + js(fn.getCallingConventionName())
                    + ",\"body_bytes\":" + bodyBytes
                    + ",\"body_ranges\":" + bodyRanges
                    + ",\"ranges\":" + rangesJson.toString()
                    + ",\"insn_count\":" + insnCount
                    + ",\"indirect_calls\":" + indirectCalls
                    + "}");
            }
            w.write("\n  ],\n");

            // 6. Inter-function call edges (including tail jumps, external calls, address-taken fnptrs)
            w.write("  \"call_edges\": [\n");
            first = true;
            fit = fm.getFunctions(true);
            while (fit.hasNext() && !monitor.isCancelled()) {
                Function fn = fit.next();
                if (fn.isExternal()) continue;
                long callerVa = fn.getEntryPoint().getOffset();
                Set<String> dedup = new HashSet<>();
                InstructionIterator iit = listing.getInstructions(fn.getBody(), true);
                while (iit.hasNext()) {
                    Instruction ins = iit.next();
                    Reference[] refs = ins.getReferencesFrom();
                    for (Reference ref : refs) {
                        Address to = ref.getToAddress();
                        RefType rt = ref.getReferenceType();
                        boolean isCall = rt.isCall();
                        boolean isJump = rt.isJump();
                        boolean isData = rt.isData() || rt.isRead() || rt.isWrite();

                        if (to.isExternalAddress()) {
                            Symbol extSym = symTab.getPrimarySymbol(to);
                            String extName = extSym != null ? extSym.getName() : ("EXT_" + Long.toHexString(to.getOffset()));
                            String extNs = (extSym != null && extSym.getParentNamespace() != null)
                                    ? extSym.getParentNamespace().getName(true) : "";
                            String kind = isCall ? "external_call" : (isJump ? "external_tail" : "external_ref");
                            String key = "E|" + to.getOffset() + "|" + kind;
                            if (dedup.add(key)) {
                                if (!first) w.write(",\n");
                                first = false;
                                w.write("    {\"caller\":" + callerVa
                                    + ",\"callee\":" + to.getOffset()
                                    + ",\"callee_ext\":1"
                                    + ",\"callee_name\":" + js(extName)
                                    + ",\"callee_ns\":" + js(extNs)
                                    + ",\"kind\":" + js(kind)
                                    + ",\"ref_type\":" + js(rt.getName())
                                    + "}");
                            }
                            continue;
                        }

                        if (!to.isMemoryAddress()) continue;

                        // Check if target is a function (entry or containing)
                        Function targetFn = fm.getFunctionAt(to);
                        if (targetFn == null && (isCall || isJump)) {
                            targetFn = fm.getFunctionContaining(to);
                        }
                        if (targetFn != null) {
                            long calleeVa = targetFn.getEntryPoint().getOffset();
                            if (calleeVa == callerVa && !isCall) {
                                // Internal branch within same function
                                continue;
                            }
                            String kind;
                            if (isCall) {
                                kind = targetFn.isThunk() ? "call_thunk" : "call";
                            } else if (isJump) {
                                kind = "tail_jump";
                            } else if (isData && to.equals(targetFn.getEntryPoint())) {
                                kind = "fnptr_ref";
                            } else {
                                continue;
                            }
                            String key = "M|" + calleeVa + "|" + kind;
                            if (dedup.add(key)) {
                                if (!first) w.write(",\n");
                                first = false;
                                w.write("    {\"caller\":" + callerVa
                                    + ",\"callee\":" + calleeVa
                                    + ",\"callee_ext\":0"
                                    + ",\"kind\":" + js(kind)
                                    + ",\"ref_type\":" + js(rt.getName())
                                    + "}");
                            }
                        } else if (isCall || isJump) {
                            // Indirect call through IAT pointer: check if `to` has an external pointer reference
                            Reference[] ptrRefs = refMgr.getReferencesFrom(to);
                            for (Reference pr : ptrRefs) {
                                Address pto = pr.getToAddress();
                                if (pto.isExternalAddress()) {
                                    Symbol extSym = symTab.getPrimarySymbol(pto);
                                    String extName = extSym != null ? extSym.getName() : ("EXT_" + Long.toHexString(pto.getOffset()));
                                    String extNs = (extSym != null && extSym.getParentNamespace() != null)
                                            ? extSym.getParentNamespace().getName(true) : "";
                                    String kind = isCall ? "iat_call" : "iat_tail";
                                    String key = "I|" + pto.getOffset() + "|" + kind;
                                    if (dedup.add(key)) {
                                        if (!first) w.write(",\n");
                                        first = false;
                                        w.write("    {\"caller\":" + callerVa
                                            + ",\"callee\":" + pto.getOffset()
                                            + ",\"callee_ext\":1"
                                            + ",\"callee_name\":" + js(extName)
                                            + ",\"callee_ns\":" + js(extNs)
                                            + ",\"kind\":" + js(kind)
                                            + ",\"ref_type\":" + js(rt.getName())
                                            + "}");
                                    }
                                }
                            }
                        }
                    }
                }
            }
            w.write("\n  ],\n");

            // 7. Function -> String references (includes Ghidra constant-propagated string refs)
            w.write("  \"func_strings\": [\n");
            first = true;
            fit = fm.getFunctions(true);
            while (fit.hasNext() && !monitor.isCancelled()) {
                Function fn = fit.next();
                if (fn.isExternal()) continue;
                long fva = fn.getEntryPoint().getOffset();
                Set<Long> seenStr = new HashSet<>();
                InstructionIterator iit = listing.getInstructions(fn.getBody(), true);
                while (iit.hasNext()) {
                    Instruction ins = iit.next();
                    for (Reference ref : ins.getReferencesFrom()) {
                        Address to = ref.getToAddress();
                        if (stringMap.containsKey(to) && seenStr.add(to.getOffset())) {
                            if (!first) w.write(",\n");
                            first = false;
                            w.write("    {\"func_va\":" + fva + ",\"str_va\":" + to.getOffset() + "}");
                        }
                    }
                }
            }
            w.write("\n  ],\n");

            // 8. Function -> non-default data symbol refs (vftables in ctors/dtors, RTTI, globals)
            w.write("  \"func_sym_refs\": [\n");
            first = true;
            fit = fm.getFunctions(true);
            while (fit.hasNext() && !monitor.isCancelled()) {
                Function fn = fit.next();
                if (fn.isExternal()) continue;
                long fva = fn.getEntryPoint().getOffset();
                Set<Long> seenSym = new HashSet<>();
                InstructionIterator iit = listing.getInstructions(fn.getBody(), true);
                while (iit.hasNext()) {
                    Instruction ins = iit.next();
                    for (Reference ref : ins.getReferencesFrom()) {
                        Address to = ref.getToAddress();
                        if (!to.isMemoryAddress()) continue;
                        if (stringMap.containsKey(to)) continue;
                        if (fm.getFunctionAt(to) != null) continue;
                        Symbol sym = symTab.getPrimarySymbol(to);
                        if (sym != null && !"DEFAULT".equals(sym.getSource().toString())) {
                            if (seenSym.add(to.getOffset())) {
                                String ns = sym.getParentNamespace() != null ? sym.getParentNamespace().getName(true) : "";
                                if (!first) w.write(",\n");
                                first = false;
                                w.write("    {\"func_va\":" + fva
                                    + ",\"sym_va\":" + to.getOffset()
                                    + ",\"sym_name\":" + js(sym.getName())
                                    + ",\"sym_ns\":" + js(ns)
                                    + ",\"ref_type\":" + js(ref.getReferenceType().getName())
                                    + "}");
                            }
                        }
                    }
                }
            }
            w.write("\n  ],\n");

            // 9. Data-to-Function references (vtable slots, Lua tolua callback tables, static init tables)
            w.write("  \"data_to_func_refs\": [\n");
            first = true;
            fit = fm.getFunctions(true);
            while (fit.hasNext() && !monitor.isCancelled()) {
                Function fn = fit.next();
                if (fn.isExternal()) continue;
                long fva = fn.getEntryPoint().getOffset();
                ReferenceIterator rit = refMgr.getReferencesTo(fn.getEntryPoint());
                while (rit.hasNext()) {
                    Reference ref = rit.next();
                    Address from = ref.getFromAddress();
                    if (!from.isMemoryAddress()) continue;
                    // Only data/table sources (not inside another function's instructions)
                    if (fm.getFunctionContaining(from) != null) continue;
                    if (!first) w.write(",\n");
                    first = false;
                    // Find nearest primary symbol at or before `from` (e.g. vftable base)
                    Symbol sym = symTab.getPrimarySymbol(from);
                    String symName = sym != null ? sym.getName() : null;
                    String symNs = (sym != null && sym.getParentNamespace() != null) ? sym.getParentNamespace().getName(true) : null;
                    w.write("    {\"from_va\":" + from.getOffset()
                        + ",\"to_func_va\":" + fva
                        + ",\"ref_type\":" + js(ref.getReferenceType().getName())
                        + ",\"from_sym\":" + js(symName)
                        + ",\"from_ns\":" + js(symNs)
                        + "}");
                }
            }
            w.write("\n  ]\n");
            w.write("}\n");
            }
            if (monitor.isCancelled()) {
                throw new CancelledException("ExportGraph cancelled before completion");
            }
            try {
                Files.move(tmpFile, outFile, StandardCopyOption.REPLACE_EXISTING, StandardCopyOption.ATOMIC_MOVE);
            } catch (AtomicMoveNotSupportedException e) {
                Files.move(tmpFile, outFile, StandardCopyOption.REPLACE_EXISTING);
            }
        } catch (Throwable t) {
            try {
                Files.deleteIfExists(tmpFile);
            } catch (Throwable cleanupErr) {
                t.addSuppressed(cleanupErr);
            }
            throw t;
        }

        println("ExportGraph: wrote " + outPath);
    }
}
