/**
 * @name Export Rust string literals
 * @description Exports string literals from source files for .lsp/.ini/FMOD/format key coverage audits.
 * @kind table
 * @id rbr/export-string-keys
 */

import rust

string enclosingFnName(AstNode n) {
  exists(Function f | f = n.getEnclosingCallable() | result = f.getName().getText())
  or
  not exists(Function f | f = n.getEnclosingCallable()) and
  result = ""
}

int enclosingFnLine(AstNode n) {
  exists(Function f | f = n.getEnclosingCallable() | result = f.getLocation().getStartLine())
  or
  not exists(Function f | f = n.getEnclosingCallable()) and
  result = 0
}

from StringLiteralExpr s
where s.fromSource() and not s.isFromMacroExpansion()
select
  s.getLocation().getFile().getRelativePath() as file,
  s.getLocation().getStartLine() as line,
  enclosingFnName(s) as fn_name,
  enclosingFnLine(s) as fn_line,
  s.getTextValue() as literal
