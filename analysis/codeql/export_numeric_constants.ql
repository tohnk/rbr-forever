/**
 * @name Export Rust numeric constants
 * @description Exports float and hex/large integer constants from source files for domain constant audits.
 * @kind table
 * @id rbr/export-numeric-constants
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

string literalKind(NumberLiteralExpr n) {
  n instanceof FloatLiteralExpr and result = "float"
  or
  n instanceof IntegerLiteralExpr and result = "int"
}

from NumberLiteralExpr n
where
  n.fromSource() and
  not n.isFromMacroExpansion() and
  (
    n instanceof FloatLiteralExpr
    or
    n.getTextValue().matches("0x%")
    or
    n.getTextValue().length() >= 3
  )
select
  n.getLocation().getFile().getRelativePath() as file,
  n.getLocation().getStartLine() as line,
  enclosingFnName(n) as fn_name,
  enclosingFnLine(n) as fn_line,
  literalKind(n) as kind,
  n.getTextValue() as literal
