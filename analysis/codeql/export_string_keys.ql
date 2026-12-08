/**
 * @name Export Rust string literals
 * @description Exports string literals from source files for .lsp/.ini/FMOD/format key coverage audits.
 * @kind table
 * @id rbr/export-string-keys
 */

import rust

Function enclosingFunction(AstNode n) {
  result = n.getEnclosingCallable()
  or
  exists(ClosureExpr cl | cl = n.getEnclosingCallable() |
    result = enclosingFunction(cl)
  )
}

string enclosingFnName(AstNode n) {
  exists(Function f | f = enclosingFunction(n) | result = f.getName().getText())
  or
  not exists(enclosingFunction(n)) and
  result = ""
}

int enclosingFnLine(AstNode n) {
  exists(Function f | f = enclosingFunction(n) | result = f.getLocation().getStartLine())
  or
  not exists(enclosingFunction(n)) and
  result = 0
}

from LiteralExpr s
where
  s.fromSource() and
  not s.isFromMacroExpansion() and
  (
    s instanceof StringLiteralExpr
    or
    s.getTextValue().regexpMatch("(?s)^[bc]r?#*\".*\"#*$")
  )
select
  s.getLocation().getFile().getRelativePath() as file,
  s.getLocation().getStartLine() as line,
  enclosingFnName(s) as fn_name,
  enclosingFnLine(s) as fn_line,
  s.getTextValue() as literal
