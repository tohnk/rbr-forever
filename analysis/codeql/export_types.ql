/**
 * @name Export Rust types
 * @description Exports all source-defined structs and enums with location and member counts.
 * @kind table
 * @id rbr/export-types
 */

import rust

string typeKind(TypeItem t) {
  t instanceof Struct and result = "struct"
  or
  t instanceof Enum and result = "enum"
  or
  t instanceof Union and result = "union"
}

int memberCount(TypeItem t) {
  exists(Struct s | s = t |
    result = count(StructField sf | sf = s.getFieldList().(StructFieldList).getAField())
      + count(TupleField tf | tf = s.getFieldList().(TupleFieldList).getAField())
  )
  or
  exists(Enum e | e = t |
    result = count(Variant v | v = e.getVariantList().getAVariant())
  )
  or
  exists(Union u | u = t |
    result = count(StructField sf | sf = u.getStructFieldList().getAField())
  )
}

from TypeItem t
where t.fromSource() and not t.isFromMacroExpansion()
select
  t.getLocation().getFile().getRelativePath() as file,
  t.getLocation().getStartLine() as start_line,
  t.getLocation().getEndLine() as end_line,
  typeKind(t) as kind,
  t.getName().getText() as name,
  memberCount(t) as member_count
