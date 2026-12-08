// Commits inferred argument storage bottom-up on a 32-bit x86 Ghidra program that already has its control flow.
// Ported from NBA 2K14 (`analysis/tools/ghidra/ModelSignatures.java`) for optional use on 32-bit x86 RBR binaries
// (`RichardBurnsRally_SSE.exe`, `NGP.dll`, `HedgeHog3D.dll`, `LocoMotion.dll`, `rbr_rx.dll`).
// Data types are not committed: a type guess can turn a bit copy into a numeric conversion in decompiled C.
//
// This does what Ghidra's DecompilerParameterIdCmd does, with one critical 32-bit x86 fix: that command records an
// x87 result as ten raw bytes, and under MSVC 32-bit conventions a ten-byte value (even float10) is treated as
// returned through a non-existent hidden stack pointer. Every caller analyzed after it then appears to pass an extra
// stack argument it never pushes, shifting real stack parameters by 4 bytes and losing the returned value in C.
// Storing a 10-byte result explicitly in ST0 before callers are analyzed avoids this corruption.
//
// Guarded to refuse non-32-bit binaries (e.g., skip on 64-bit `NgpFmodDaemon.exe`, where x86-64 returns floats in XMM0).
//@category Analysis

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;

import generic.cache.CachingPool;
import generic.cache.CountingBasicFactory;
import generic.concurrent.ConcurrentGraphQ;
import generic.concurrent.GThreadPool;
import generic.concurrent.QRunnable;
import ghidra.app.decompiler.DecompInterface;
import ghidra.app.decompiler.DecompileOptions;
import ghidra.app.decompiler.DecompileResults;
import ghidra.app.plugin.core.analysis.AutoAnalysisManager;
import ghidra.app.util.headless.HeadlessScript;
import ghidra.program.model.address.Address;
import ghidra.program.model.address.AddressSet;
import ghidra.program.model.data.Float10DataType;
import ghidra.program.model.lang.CompilerSpec;
import ghidra.program.model.lang.Register;
import ghidra.program.model.listing.AutoParameterType;
import ghidra.program.model.listing.Function;
import ghidra.program.model.listing.Function.FunctionUpdateType;
import ghidra.program.model.listing.FunctionManager;
import ghidra.program.model.listing.Parameter;
import ghidra.program.model.listing.ParameterImpl;
import ghidra.program.model.listing.ReturnParameterImpl;
import ghidra.program.model.listing.Variable;
import ghidra.program.model.listing.VariableStorage;
import ghidra.program.model.pcode.HighParamID;
import ghidra.program.model.symbol.SourceType;
import ghidra.program.model.util.AcyclicCallGraphBuilder;
import ghidra.util.graph.AbstractDependencyGraph;
import ghidra.util.task.TaskMonitor;

public class ModelSignatures extends HeadlessScript {
    private static final int TIMEOUT_SECONDS = 60;
    private final AtomicInteger stored = new AtomicInteger(), floats = new AtomicInteger(), failed = new AtomicInteger();

    private class Decompilers extends CountingBasicFactory<DecompInterface> {
        @Override
        public DecompInterface doCreate(int itemNumber) throws IOException {
            DecompInterface decompiler = new DecompInterface();
            decompiler.toggleCCode(false);
            decompiler.toggleParamMeasures(true);
            decompiler.toggleSyntaxTree(false);
            decompiler.setSimplificationStyle("paramid");
            DecompileOptions options = new DecompileOptions();
            options.setEliminateUnreachable(false);
            options.grabFromProgram(currentProgram);
            decompiler.setOptions(options);
            decompiler.openProgram(currentProgram);
            return decompiler;
        }

        @Override
        public void doDispose(DecompInterface decompiler) { decompiler.dispose(); }
    }

    /** A forced-indirect result reports the pointer as its type, so look at the formal one. */
    private static boolean hiddenTenByteResult(Function f) {
        Parameter result = f.getReturn();
        return result != null && result.isForcedIndirect() && result.getFormalDataType().getLength() == 10;
    }

    /** Put the result in ST0 by explicit storage. A hidden pointer, if there is one, goes, and the stack parameters after it move back. */
    private void storeFloatResult(Function f) throws Exception {
        boolean hidden = false;
        for (Parameter q : f.getParameters()) {
            if (q.getAutoParameterType() == AutoParameterType.RETURN_STORAGE_PTR && q.isStackVariable()) {
                hidden = true;
            }
        }
        List<Variable> params = new ArrayList<>();
        for (Parameter q : f.getParameters()) {
            if (q.getAutoParameterType() == AutoParameterType.RETURN_STORAGE_PTR) continue;
            if (hidden && q.isStackVariable()) {
                params.add(new ParameterImpl(q.getName(), q.getDataType(), q.getStackOffset() - 4, currentProgram, SourceType.ANALYSIS));
            } else {
                params.add(new ParameterImpl(q.getName(), q.getDataType(), q.getVariableStorage(), currentProgram, SourceType.ANALYSIS));
            }
        }
        Variable result = new ReturnParameterImpl(
            Float10DataType.dataType,
            new VariableStorage(currentProgram, currentProgram.getRegister("ST0")),
            currentProgram
        );
        f.updateFunction(f.getCallingConventionName(), result, params, FunctionUpdateType.CUSTOM_STORAGE, true, SourceType.ANALYSIS);
    }

    private void analyze(DecompInterface decompiler, Function f, TaskMonitor taskMonitor) {
        if (f == null || f.isThunk() || f.isExternal() || f.getSignatureSource() != SourceType.DEFAULT) return;
        try {
            DecompileResults results = decompiler.decompileFunction(f, TIMEOUT_SECONDS, taskMonitor);
            if (!results.decompileCompleted()) { failed.incrementAndGet(); return; }
            HighParamID id = results.getHighParamID();
            id.storeParametersToDatabase(false, SourceType.ANALYSIS);
            if (id.getNumOutputs() > 0 && id.getOutput(0).getVarnode().getSize() == 10) {
                storeFloatResult(f);
                floats.incrementAndGet();
            } else {
                id.storeReturnToDatabase(false, SourceType.ANALYSIS);
            }
            stored.incrementAndGet();
            if (f.getStackPurgeSize() == 0 && f.getParameterCount() > 0
                && f.getCallingConventionName().equals(CompilerSpec.CALLING_CONVENTION_stdcall)) {
                f.setCallingConvention(CompilerSpec.CALLING_CONVENTION_cdecl);
            }
        } catch (Exception e) {
            if (failed.incrementAndGet() <= 12) println("MODEL signature failed 0x" + f.getEntryPoint() + " " + e);
        }
    }

    @Override
    public void run() throws Exception {
        int ptrSize = currentProgram.getDefaultPointerSize();
        Register st0 = currentProgram.getRegister("ST0");
        if (ptrSize != 4 || st0 == null) {
            throw new IllegalStateException(
                "ModelSignatures.java targets 32-bit x86 binaries with x87 ST0 only (got pointerSize=" + ptrSize + ", ST0=" + st0 + ")"
            );
        }

        FunctionManager fm = currentProgram.getFunctionManager();
        AddressSet entries = new AddressSet();
        for (Function f : fm.getFunctions(true)) if (!f.isExternal()) entries.add(f.getEntryPoint());
        long t0 = System.currentTimeMillis();
        CachingPool<DecompInterface> decompilers = new CachingPool<>(new Decompilers());
        QRunnable<Address> runnable = (address, taskMonitor) -> {
            DecompInterface decompiler = decompilers.get();
            try { analyze(decompiler, fm.getFunctionAt(address), taskMonitor); }
            finally { decompilers.release(decompiler); }
        };
        AbstractDependencyGraph<Address> graph = new AcyclicCallGraphBuilder(currentProgram, entries, true).getDependencyGraph(monitor);
        GThreadPool threads = AutoAnalysisManager.getSharedAnalsysThreadPool();
        ConcurrentGraphQ<Address> queue = new ConcurrentGraphQ<>(runnable, graph, threads, monitor);
        try {
            for (Address entry : graph.getValues()) {
                Function f = fm.getFunctionAt(entry);
                if (f == null || f.isExternal() || f.isThunk()) continue;
                Parameter result = f.getReturn();
                if (result != null && result.getSource().isLowerOrEqualPriorityThan(SourceType.ANALYSIS)) {
                    f.setReturn(result.getDataType(), result.getVariableStorage(), SourceType.DEFAULT);
                }
                if (f.getSignatureSource().isLowerOrEqualPriorityThan(SourceType.ANALYSIS)) {
                    f.setSignatureSource(SourceType.DEFAULT);
                }
            }
            queue.execute();
        } finally {
            queue.dispose();
            decompilers.dispose();
        }
        // A function in a call cycle can be analyzed after one of its callers, so check again for any ten-byte result.
        int late = 0;
        for (Function f : fm.getFunctions(true)) {
            if (f.isExternal() || f.isThunk() || !hiddenTenByteResult(f)) continue;
            storeFloatResult(f);
            late++;
        }
        println("MODEL signatures stored=" + stored + " float_results=" + floats + " late_float_results=" + late
                + " failed=" + failed + " seconds=" + (System.currentTimeMillis() - t0) / 1000);
        if (stored.get() == 0) throw new RuntimeException("Signature commit stored nothing");
    }
}
