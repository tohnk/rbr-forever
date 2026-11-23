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

from Function f
where f.fromSource() and not f.isFromMacroExpansion()
select
  f.getLocation().getFile().getRelativePath() as file,
  f.getLocation().getStartLine() as start_line,
  f.getLocation().getEndLine() as end_line,
  f.getName().getText() as name,
  implTargetOf(f) as impl_target,
  visibilityOf(f) as visibility
