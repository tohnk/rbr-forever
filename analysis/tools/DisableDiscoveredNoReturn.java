// Headless Ghidra pre-script: disable the heuristic "Non-Returning Functions - Discovered"
// analyzer before initial auto-analysis, while keeping "Non-Returning Functions - Known"
// enabled. Prevents Ghidra from falsely marking MSVCR71.DLL::operator_delete and returning
// Warthog debug-log wrappers (e.g. 0x0043c8e0) as NoReturn and truncating hundreds of callers.
// Read-only with respect to the input binary.
//@category Analysis

import ghidra.app.script.GhidraScript;

public class DisableDiscoveredNoReturn extends GhidraScript {

    @Override
    protected void run() throws Exception {
        setAnalysisOption(currentProgram, "Non-Returning Functions - Discovered", "false");
        println("DisableDiscoveredNoReturn: disabled 'Non-Returning Functions - Discovered' (Known remains enabled)");
    }
}
