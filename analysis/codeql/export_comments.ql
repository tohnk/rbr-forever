/**
 * @name Export provenance and VA comments
 * @description Exports non-doc source comments mentioning Provenance or hexadecimal virtual addresses.
 *   Note: `codeql/rust-all 0.2.26` stores Rust doc comments in `DocComment` (without a `text` column),
 *   so `build_codeql_map.py:build_sqlite()` supplements this export with exact Rust doc-comment extraction from source.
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
