/**
 * @name Export Rust call edges
 * @description Exports static intra-workspace call edges between source functions.
 * @kind table
 * @id rbr/export-calls
 */

import rust

from Call c, Function caller, Function callee
where
  c.fromSource() and
  caller = c.getEnclosingCallable() and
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
