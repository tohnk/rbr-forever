/**
 * @name Export Rust functions
 * @description Exports all source-defined Rust functions/methods with crate, file, span, impl target, and visibility.
 * @kind table
 * @id rbr/export-functions
 */

import rust

string implTargetOf(Function f) {
  exists(Impl imp | imp.getAssocItemList().getAnAssocItem() = f |
    result = imp.getSelfTy().toString()
  )
  or
  not exists(Impl imp | imp.getAssocItemList().getAnAssocItem() = f) and
  result = ""
}

string visibilityOf(Function f) {
  if f.hasVisibility() then result = f.getVisibility().toString() else result = "private"
}

predicate hasTestAttr(Function f) {
  exists(Attr a | a = f.getAnAttr() |
    a.getMeta().getMetaPath().toString() = "test"
    or
    a.getMeta().getMetaPath().toString().matches("%::test")
  )
}

predicate isTestModule(Module m) {
  exists(Attr a | a = m.getAnAttr() | a.getMeta() instanceof CfgMeta) and
  (
    m.getName().getText().toLowerCase().matches("%test%")
    or
    exists(Function tf | tf.getParentNode+() = m and hasTestAttr(tf))
  )
}

int isTestFn(Function f) {
  if
    hasTestAttr(f)
    or
    exists(Module m | m = f.getParentNode+() and isTestModule(m))
    or
    f.getLocation().getFile().getRelativePath().matches("%/tests/%")
    or
    f.getLocation().getFile().getRelativePath().matches("%_test.rs")
  then result = 1
  else result = 0
}

from Function f
where f.fromSource() and not f.isFromMacroExpansion()
select
  f.getLocation().getFile().getRelativePath() as file,
  f.getLocation().getStartLine() as start_line,
  f.getLocation().getEndLine() as end_line,
  f.getName().getText() as name,
  implTargetOf(f) as impl_target,
  visibilityOf(f) as visibility,
  isTestFn(f) as is_test
