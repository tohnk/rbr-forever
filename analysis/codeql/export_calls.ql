/**
 * @name Export Rust call edges
 * @description Exports static intra-workspace call edges between source functions.
 * @kind table
 * @id rbr/export-calls
 */

import rust

Function enclosingFunction(AstNode n) {
  result = n.getEnclosingCallable()
  or
  exists(ClosureExpr cl | cl = n.getEnclosingCallable() |
    result = enclosingFunction(cl)
  )
}

from Call c, Function caller, Function callee
where
  c.fromSource() and
  not c.isFromMacroExpansion() and
  caller = enclosingFunction(c) and
  caller.fromSource() and
  callee = c.getStaticTarget() and
  callee.fromSource()
select
  caller.getLocation().getFile().getRelativePath() as caller_file,
  caller.getLocation().getStartLine() as caller_line,
  caller.getName().getText() as caller_name,
  callee.getLocation().getFile().getRelativePath() as callee_file,
  callee.getLocation().getStartLine() as callee_line,
  callee.getName().getText() as callee_name,
  c.getLocation().getStartLine() as call_line
