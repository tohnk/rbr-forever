/**
 * @name Export Rust numeric constants
 * @description Exports float and hex/large integer constants from source files for domain constant audits.
 * @kind table
 * @id rbr/export-numeric-constants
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

string literalKind(NumberLiteralExpr n) {
  n instanceof FloatLiteralExpr and result = "float"
  or
  n instanceof IntegerLiteralExpr and result = "int"
}

string signedLiteralText(NumberLiteralExpr n) {
  exists(PrefixExpr p | p.getOperatorName() = "-" and p.getExpr() = n) and
  result = "-" + n.getTextValue()
  or
  not exists(PrefixExpr p | p.getOperatorName() = "-" and p.getExpr() = n) and
  result = n.getTextValue()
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
  signedLiteralText(n) as literal
