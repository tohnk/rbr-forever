/**
 * @name Export provenance and VA comments
 * @description Exports source comments mentioning Provenance or hexadecimal virtual addresses.
 * @kind table
 * @id rbr/export-comments
 */

import rust

from Comment c
where
  c.fromSource() and
  (
    c.getText().regexpMatch("(?si).*provenance.*")
    or
    c.getText().regexpMatch("(?s).*0x[0-9a-fA-F]{6,16}.*")
  )
select
  c.getLocation().getFile().getRelativePath() as file,
  c.getLocation().getStartLine() as line,
  c.getText() as text
