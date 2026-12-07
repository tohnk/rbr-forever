//! DirectX binary `.x` (`xof 0303bin 0032` / `0302bin`) mesh and `.xform` instance matrix parser
//! for BTB / `rbr_rx.dll` stages (`RX_CONTENT/Tracks/<stage>/Objects.zip`).
//!
//! Independently derived from `Bareyo` / `Bareyo II` `.x` meshes and `Plugins/rbr_rx.dll`:
//! - Binary XOF token stream: `NAME(1)`, `STRING(2)`, `INTEGER(3)`, `GUID(5)`, `INTEGER_LIST(6)`,
//!   `FLOAT_LIST(7)`, `OBRACE(10)`, `CBRACE(11)`, `TEMPLATE(31)`.
//! - Decodes `Mesh`, `MeshNormals`, `MeshTextureCoords`, `MeshMaterialList` (`Material` +
//!   `TextureFilename`), and D3D9 `DeclData` (`BLENDWEIGHT` + `TEXCOORD1` for `BTB_DiffuseVertLerp`).

use crate::reader::{Reader, decode_latin1};
use crate::{FormatError, Result};

/// One material slot declared inside an `.x` `MeshMaterialList`.
#[derive(Debug, Clone, Default)]
pub struct XMaterial {
    pub diffuse_rgba: [f32; 4],
    /// In BTB/RX `.x` files, `TextureFilename` holds the `materials.ini` material section key
    /// (e.g. `"TexturasBareyo\\Materials\\texturabareyo_b"`).
    pub texture_name: String,
}

/// Decoded mesh from a DirectX `.x` file (coordinates in native DirectX / BTB LH Y-up space).
#[derive(Debug, Clone, Default)]
pub struct XMesh {
    pub positions: Vec<[f32; 3]>,
    /// Triangulated face vertex indices (`faces.len()` triangles; quads/polygons fanned cleanly).
    pub triangles: Vec<[u32; 3]>,
    /// Material index per triangulated face (matches `materials`).
    pub tri_materials: Vec<u32>,
    pub normals: Vec<[f32; 3]>,
    /// Optional normal index per triangulated face (when `MeshNormals` uses indexed normals).
    pub tri_normal_indices: Vec<[u32; 3]>,
    /// Primary UV0 per vertex (`positions.len()` when present).
    pub uv0: Vec<[f32; 2]>,
    /// Optional secondary UV1 per vertex from D3D9 `DeclData` (`Usage=5, UsageIndex=1`) or `FVFData` set 0.
    pub uv1: Vec<[f32; 2]>,
    /// Optional tertiary UV2 per vertex from D3D9 `DeclData` (`Usage=5, UsageIndex=2`) or `FVFData` set 1.
    pub uv2: Vec<[f32; 2]>,
    /// Optional quaternary UV3 per vertex from D3D9 `DeclData` (`Usage=5, UsageIndex=3`) or `FVFData` set 2.
    pub uv3: Vec<[f32; 2]>,
    /// Optional vertex blend weight `[0..1]` per vertex from `DeclData` (`Usage=1 BLENDWEIGHT`).
    pub blend_weights: Vec<f32>,
    /// Optional per-vertex tangent vectors from `DeclData` (`Usage=6 D3DDECLUSAGE_TANGENT`).
    pub tangents: Vec<[f32; 3]>,
    /// Optional per-vertex binormal vectors from `DeclData` (`Usage=7 D3DDECLUSAGE_BINORMAL`).
    pub binormals: Vec<[f32; 3]>,
    pub materials: Vec<XMaterial>,
}

/// Parses a `.xform` binary file containing `N` packed 64-byte (`16 × f32`) D3D9 4×4 matrices.
///
/// Provenance: rbr_rx_dll:0x1001dc40
pub fn parse_xforms(data: &[u8]) -> Result<Vec<[f32; 16]>> {
    if data.len() < 64 {
        return Err(FormatError::InvalidData {
            context: "xform",
            detail: format!("xform too small ({} bytes)", data.len()),
        });
    }
    let count = data.len() / 64;
    let mut r = Reader::new(data);
    let mut out = Vec::with_capacity(count);
    for _ in 0..count {
        let mut m = [0.0f32; 16];
        for slot in &mut m {
            *slot = r.read_f32()?;
        }
        out.push(m);
    }
    Ok(out)
}

#[derive(Debug)]
enum XToken {
    Name(String),
    Str(String),
    Int(u32),
    IntList(Vec<u32>),
    FloatList(Vec<f32>),
    OBrace,
    CBrace,
    Template,
    Other,
}

impl XMesh {
    /// Parses a binary DirectX `.x` file (`xof 0302bin 0032` / `xof 0303bin 0032`).
    ///
    /// Provenance: rbr_rx_dll:0x10018e60, rbr_rx_dll:0x1001eaa0
    pub fn parse(data: &[u8]) -> Result<Self> {
        if data.len() < 16 || &data[0..4] != b"xof " {
            return Err(FormatError::InvalidMagic {
                expected: "xof ",
                actual: format!("{:?}", data.get(0..4)),
            });
        }
        let format_tag = &data[8..12];
        if format_tag != b"bin " {
            return Err(FormatError::InvalidData {
                context: "xfile",
                detail: format!(
                    "unsupported .x format '{}' (expected binary 'bin ')",
                    decode_latin1(format_tag)
                ),
            });
        }
        let float_bits = if &data[12..16] == b"0064" { 64 } else { 32 };

        let tokens = tokenize_binary_x(&data[16..], float_bits)?;
        let mut mesh = Self::default();
        let mut i = 0usize;

        while i < tokens.len() {
            match &tokens[i] {
                XToken::Template => {
                    i = skip_block(&tokens, i + 1);
                }
                XToken::Name(name) if name.eq_ignore_ascii_case("Mesh") => {
                    // Optional instance name before `{`.
                    let mut j = i + 1;
                    if matches!(tokens.get(j), Some(XToken::Name(_))) {
                        j += 1;
                    }
                    if matches!(tokens.get(j), Some(XToken::OBrace)) {
                        i = parse_mesh_block(&tokens, j + 1, &mut mesh)?;
                    } else {
                        i += 1;
                    }
                }
                _ => i += 1,
            }
        }

        if mesh.positions.is_empty() {
            return Err(FormatError::InvalidData {
                context: "xfile",
                detail: "no Mesh vertex data found in .x file".to_string(),
            });
        }
        Ok(mesh)
    }
}

fn tokenize_binary_x(bytes: &[u8], float_bits: u32) -> Result<Vec<XToken>> {
    let mut r = Reader::new(bytes);
    let mut out = Vec::new();
    while r.remaining() >= 2 {
        let tok = r.read_u16()?;
        match tok {
            1 => {
                let len = r.read_u32()? as usize;
                let s = decode_latin1(r.read_bytes(len)?);
                out.push(XToken::Name(s));
            }
            2 => {
                let len = r.read_u32()? as usize;
                let s = decode_latin1(r.read_bytes(len)?);
                out.push(XToken::Str(s));
            }
            3 => out.push(XToken::Int(r.read_u32()?)),
            5 => {
                let _guid = r.read_bytes(16)?;
                out.push(XToken::Other);
            }
            6 => {
                let n = r.read_u32()? as usize;
                let bytes_needed = n.checked_mul(4).ok_or_else(|| FormatError::InvalidData {
                    context: "xfile.int_list",
                    detail: format!("overflowing integer list count {n}"),
                })?;
                if bytes_needed > r.remaining() {
                    return Err(FormatError::UnexpectedEof {
                        offset: r.pos(),
                        needed: bytes_needed,
                        available: r.remaining(),
                    });
                }
                let mut vals = Vec::with_capacity(n);
                for _ in 0..n {
                    vals.push(r.read_u32()?);
                }
                out.push(XToken::IntList(vals));
            }
            7 => {
                let n = r.read_u32()? as usize;
                let elem_bytes = if float_bits == 64 { 8usize } else { 4usize };
                let bytes_needed = n
                    .checked_mul(elem_bytes)
                    .ok_or_else(|| FormatError::InvalidData {
                        context: "xfile.float_list",
                        detail: format!("overflowing float list count {n}"),
                    })?;
                if bytes_needed > r.remaining() {
                    return Err(FormatError::UnexpectedEof {
                        offset: r.pos(),
                        needed: bytes_needed,
                        available: r.remaining(),
                    });
                }
                let mut vals = Vec::with_capacity(n);
                if float_bits == 64 {
                    for _ in 0..n {
                        vals.push(f64::from_bits(r.read_u64()?) as f32);
                    }
                } else {
                    for _ in 0..n {
                        vals.push(r.read_f32()?);
                    }
                }
                out.push(XToken::FloatList(vals));
            }
            10 => out.push(XToken::OBrace),
            11 => out.push(XToken::CBrace),
            31 => out.push(XToken::Template),
            _ => {
                // Punctuation / template keywords (12..55) have no payload.
                out.push(XToken::Other);
            }
        }
    }
    Ok(out)
}

fn skip_block(tokens: &[XToken], mut i: usize) -> usize {
    let mut depth = 0usize;
    let mut entered = false;
    while i < tokens.len() {
        match tokens[i] {
            XToken::OBrace => {
                depth += 1;
                entered = true;
            }
            XToken::CBrace if depth > 0 => {
                depth -= 1;
                if entered && depth == 0 {
                    return i + 1;
                }
            }
            _ => {}
        }
        i += 1;
    }
    i
}

/// Helper cursor flattening consecutive `Int` / `IntList` tokens into a uniform `u32` stream.
struct ScalarStream<'a> {
    tokens: &'a [XToken],
    idx: usize,
    sub: usize,
}

impl<'a> ScalarStream<'a> {
    fn new(tokens: &'a [XToken], start: usize) -> Self {
        Self {
            tokens,
            idx: start,
            sub: 0,
        }
    }

    fn next_u32(&mut self) -> Option<u32> {
        while self.idx < self.tokens.len() {
            match &self.tokens[self.idx] {
                XToken::Int(v) => {
                    self.idx += 1;
                    self.sub = 0;
                    return Some(*v);
                }
                XToken::IntList(list) => {
                    if self.sub < list.len() {
                        let v = list[self.sub];
                        self.sub += 1;
                        if self.sub >= list.len() {
                            self.idx += 1;
                            self.sub = 0;
                        }
                        return Some(v);
                    }
                    self.idx += 1;
                    self.sub = 0;
                }
                XToken::Other => {
                    self.idx += 1;
                    self.sub = 0;
                }
                _ => return None,
            }
        }
        None
    }

    fn next_f32(&mut self) -> Option<f32> {
        while self.idx < self.tokens.len() {
            match &self.tokens[self.idx] {
                XToken::FloatList(list) => {
                    if self.sub < list.len() {
                        let v = list[self.sub];
                        self.sub += 1;
                        if self.sub >= list.len() {
                            self.idx += 1;
                            self.sub = 0;
                        }
                        return Some(v);
                    }
                    self.idx += 1;
                    self.sub = 0;
                }
                XToken::Other => {
                    self.idx += 1;
                    self.sub = 0;
                }
                _ => return None,
            }
        }
        None
    }

    fn req_u32(&mut self, context: &'static str) -> Result<u32> {
        self.next_u32().ok_or_else(|| FormatError::InvalidData {
            context,
            detail: "unexpected end of integer stream in .x block".to_string(),
        })
    }

    fn req_f32(&mut self, context: &'static str) -> Result<f32> {
        self.next_f32().ok_or_else(|| FormatError::InvalidData {
            context,
            detail: "unexpected end of float stream in .x block".to_string(),
        })
    }

    fn finish_token(&mut self) -> usize {
        if self.sub > 0 {
            self.idx += 1;
            self.sub = 0;
        }
        self.idx
    }
}

fn parse_mesh_block(tokens: &[XToken], start: usize, mesh: &mut XMesh) -> Result<usize> {
    let vert_base = u32::try_from(mesh.positions.len()).map_err(|_| FormatError::InvalidData {
        context: "xfile.mesh",
        detail: "cumulative mesh vertex count exceeds u32".to_string(),
    })?;
    let tri_base = mesh.triangles.len();
    let mat_base = u32::try_from(mesh.materials.len()).map_err(|_| FormatError::InvalidData {
        context: "xfile.mesh",
        detail: "cumulative material count exceeds u32".to_string(),
    })?;

    let mut s = ScalarStream::new(tokens, start);
    let n_verts = s.req_u32("xfile.mesh")? as usize;
    mesh.positions.reserve(n_verts.min(4096));
    for _ in 0..n_verts {
        let x = s.req_f32("xfile.mesh.verts")?;
        let y = s.req_f32("xfile.mesh.verts")?;
        let z = s.req_f32("xfile.mesh.verts")?;
        mesh.positions.push([x, y, z]);
    }

    let n_faces = s.req_u32("xfile.mesh")? as usize;
    // Track how many triangles each original polygon emits so MeshMaterialList & MeshNormals align.
    let mut face_tri_counts = Vec::with_capacity(n_faces.min(4096));
    mesh.triangles.reserve(n_faces.min(4096));
    for _ in 0..n_faces {
        let cnt = s.req_u32("xfile.mesh.faces")? as usize;
        if cnt > 65_536 {
            return Err(FormatError::InvalidData {
                context: "xfile.mesh.faces",
                detail: format!("implausible polygon vertex count {cnt}"),
            });
        }
        let mut poly = Vec::with_capacity(cnt.min(64));
        for _ in 0..cnt {
            let local_idx = s.req_u32("xfile.mesh.faces")?;
            if local_idx as usize >= n_verts {
                return Err(FormatError::InvalidData {
                    context: "xfile.mesh.faces",
                    detail: format!("face vertex index {local_idx} out of range (n_verts={n_verts})"),
                });
            }
            poly.push(vert_base + local_idx);
        }
        if poly.len() >= 3 {
            let emitted = poly.len() - 2;
            face_tri_counts.push(emitted);
            for k in 1..poly.len() - 1 {
                mesh.triangles.push([poly[0], poly[k], poly[k + 1]]);
            }
        } else {
            face_tri_counts.push(0);
        }
    }

    let mut i = s.finish_token();
    let mut end_i = tokens.len();
    while i < tokens.len() {
        match &tokens[i] {
            XToken::CBrace => {
                end_i = i + 1;
                break;
            }
            XToken::Name(name) => {
                let block_name = name.as_str();
                let mut j = i + 1;
                if matches!(tokens.get(j), Some(XToken::Name(_))) {
                    j += 1;
                }
                if !matches!(tokens.get(j), Some(XToken::OBrace)) {
                    i += 1;
                    continue;
                }
                let body = j + 1;
                if block_name.eq_ignore_ascii_case("MeshNormals") {
                    i = parse_mesh_normals(tokens, body, tri_base, mesh)?;
                } else if block_name.eq_ignore_ascii_case("MeshTextureCoords") {
                    i = parse_mesh_uvs(tokens, body, vert_base as usize, mesh)?;
                } else if block_name.eq_ignore_ascii_case("MeshMaterialList") {
                    i = parse_material_list(tokens, body, &face_tri_counts, tri_base, mat_base, mesh)?;
                } else if block_name.eq_ignore_ascii_case("DeclData") {
                    i = parse_decl_data(tokens, body, vert_base as usize, mesh)?;
                } else if block_name.eq_ignore_ascii_case("FVFData") {
                    i = parse_fvf_data(tokens, body, vert_base as usize, mesh)?;
                } else {
                    i = skip_block(tokens, j);
                }
            }
            _ => i += 1,
        }
    }
    // If an earlier mesh populated `tri_normal_indices` but this mesh had no `MeshNormals`,
    // pad its triangles to a dedicated default up-normal so it never indexes prior mesh normals.
    if !mesh.tri_normal_indices.is_empty() && mesh.tri_normal_indices.len() < mesh.triangles.len() {
        let pad_idx = u32::try_from(mesh.normals.len()).map_err(|_| FormatError::InvalidData {
            context: "xfile.normals",
            detail: "cumulative normal count exceeds u32".to_string(),
        })?;
        mesh.normals.push([0.0, 1.0, 0.0]);
        mesh.tri_normal_indices
            .resize(mesh.triangles.len(), [pad_idx, pad_idx, pad_idx]);
    }
    Ok(end_i)
}

fn parse_mesh_normals(
    tokens: &[XToken],
    start: usize,
    tri_base: usize,
    mesh: &mut XMesh,
) -> Result<usize> {
    if tri_base > 0 && mesh.tri_normal_indices.len() < tri_base {
        let pad_idx = u32::try_from(mesh.normals.len()).map_err(|_| FormatError::InvalidData {
            context: "xfile.normals",
            detail: "cumulative normal count exceeds u32".to_string(),
        })?;
        mesh.normals.push([0.0, 1.0, 0.0]);
        mesh.tri_normal_indices
            .resize(tri_base, [pad_idx, pad_idx, pad_idx]);
    } else if mesh.tri_normal_indices.len() > tri_base {
        mesh.tri_normal_indices.truncate(tri_base);
    }
    let norm_base = u32::try_from(mesh.normals.len()).map_err(|_| FormatError::InvalidData {
        context: "xfile.normals",
        detail: "cumulative normal count exceeds u32".to_string(),
    })?;
    let mut s = ScalarStream::new(tokens, start);
    let n_norms = s.req_u32("xfile.normals")? as usize;
    mesh.normals.reserve(n_norms.min(4096));
    for _ in 0..n_norms {
        let x = s.req_f32("xfile.normals")?;
        let y = s.req_f32("xfile.normals")?;
        let z = s.req_f32("xfile.normals")?;
        mesh.normals.push([x, y, z]);
    }
    let n_faces = s.req_u32("xfile.normals")? as usize;
    mesh.tri_normal_indices.reserve(n_faces.min(4096));
    for _ in 0..n_faces {
        let cnt = s.req_u32("xfile.normals")? as usize;
        if cnt > 65_536 {
            return Err(FormatError::InvalidData {
                context: "xfile.normals",
                detail: format!("implausible normal face vertex count {cnt}"),
            });
        }
        let mut poly = Vec::with_capacity(cnt.min(64));
        for _ in 0..cnt {
            let local_idx = s.req_u32("xfile.normals")?;
            if local_idx as usize >= n_norms {
                return Err(FormatError::InvalidData {
                    context: "xfile.normals",
                    detail: format!(
                        "normal index {local_idx} out of range (n_norms={n_norms})"
                    ),
                });
            }
            poly.push(norm_base + local_idx);
        }
        if poly.len() >= 3 {
            for k in 1..poly.len() - 1 {
                mesh.tri_normal_indices
                    .push([poly[0], poly[k], poly[k + 1]]);
            }
        }
    }
    Ok(skip_to_cbrace(tokens, s.finish_token()))
}

fn parse_mesh_uvs(
    tokens: &[XToken],
    start: usize,
    vert_base: usize,
    mesh: &mut XMesh,
) -> Result<usize> {
    let mut s = ScalarStream::new(tokens, start);
    let n_uvs = s.req_u32("xfile.uvs")? as usize;
    if mesh.uv0.len() < vert_base {
        mesh.uv0.resize(vert_base, [0.0, 0.0]);
    } else if mesh.uv0.len() > vert_base {
        mesh.uv0.truncate(vert_base);
    }
    mesh.uv0.reserve(n_uvs.min(4096));
    for _ in 0..n_uvs {
        let u = s.req_f32("xfile.uvs")?;
        let v = s.req_f32("xfile.uvs")?;
        mesh.uv0.push([u, v]);
    }
    Ok(skip_to_cbrace(tokens, s.finish_token()))
}

fn parse_material_list(
    tokens: &[XToken],
    start: usize,
    face_tri_counts: &[usize],
    tri_base: usize,
    mat_base: u32,
    mesh: &mut XMesh,
) -> Result<usize> {
    let mut s = ScalarStream::new(tokens, start);
    let _n_mats = s.req_u32("xfile.materials")? as usize;
    let n_face_idx = s.req_u32("xfile.materials")? as usize;
    if mesh.tri_materials.len() < tri_base {
        mesh.tri_materials.resize(tri_base, 0);
    } else if mesh.tri_materials.len() > tri_base {
        mesh.tri_materials.truncate(tri_base);
    }
    let mesh_tris = mesh.triangles.len().saturating_sub(tri_base);
    mesh.tri_materials.reserve(mesh_tris.min(4096));
    for f in 0..n_face_idx {
        let local_mat = s.req_u32("xfile.materials")?;
        let mat_idx = mat_base.saturating_add(local_mat);
        let reps = face_tri_counts.get(f).copied().unwrap_or(1);
        for _ in 0..reps {
            mesh.tri_materials.push(mat_idx);
        }
    }

    let mut i = s.finish_token();
    while i < tokens.len() {
        match &tokens[i] {
            XToken::CBrace => return Ok(i + 1),
            XToken::Name(n) if n.eq_ignore_ascii_case("Material") => {
                let mut j = i + 1;
                if matches!(tokens.get(j), Some(XToken::Name(_))) {
                    j += 1;
                }
                if matches!(tokens.get(j), Some(XToken::OBrace)) {
                    let (mat, next_i) = parse_material_block(tokens, j + 1);
                    mesh.materials.push(mat);
                    i = next_i;
                } else {
                    i += 1;
                }
            }
            XToken::OBrace => {
                i = skip_block(tokens, i);
            }
            _ => i += 1,
        }
    }
    Ok(i)
}

fn parse_material_block(tokens: &[XToken], start: usize) -> (XMaterial, usize) {
    let mut s = ScalarStream::new(tokens, start);
    let r = s.next_f32().unwrap_or(1.0);
    let g = s.next_f32().unwrap_or(1.0);
    let b = s.next_f32().unwrap_or(1.0);
    let a = s.next_f32().unwrap_or(1.0);
    // power (1) + specular (3) + emissive (3) = 7 floats
    for _ in 0..7 {
        let _ = s.next_f32();
    }
    let mut mat = XMaterial {
        diffuse_rgba: [r, g, b, a],
        texture_name: String::new(),
    };

    let mut i = s.finish_token();
    while i < tokens.len() {
        match &tokens[i] {
            XToken::CBrace => return (mat, i + 1),
            XToken::Name(n) if n.eq_ignore_ascii_case("TextureFilename") => {
                let mut j = i + 1;
                if matches!(tokens.get(j), Some(XToken::OBrace)) {
                    j += 1;
                    while j < tokens.len() {
                        match &tokens[j] {
                            XToken::Str(st) => {
                                mat.texture_name.clone_from(st);
                                j += 1;
                            }
                            XToken::CBrace => {
                                j += 1;
                                break;
                            }
                            _ => j += 1,
                        }
                    }
                    i = j;
                } else {
                    i += 1;
                }
            }
            XToken::OBrace => i = skip_block(tokens, i),
            _ => i += 1,
        }
    }
    (mat, i)
}

/// Aligns a per-vertex UV channel vector to `vert_base` (backfilling earlier submeshes from
/// `uv0` fallback) and appends `n_verts` decoded UV pairs.
fn write_uv_channel(
    dst: &mut Vec<[f32; 2]>,
    uv0: &[[f32; 2]],
    vert_base: usize,
    n_verts: usize,
    mut get_uv: impl FnMut(usize) -> [f32; 2],
) {
    if dst.len() < vert_base {
        for pv in dst.len()..vert_base {
            dst.push(uv0.get(pv).copied().unwrap_or([0.0, 0.0]));
        }
    } else if dst.len() > vert_base {
        dst.truncate(vert_base);
    }
    dst.reserve(n_verts);
    for v in 0..n_verts {
        dst.push(get_uv(v));
    }
}

/// Decodes D3D9 `DeclData` (`nElements`, `VertexElement[nElements]`, `nDWords`, `DWORD[nDWords]`)
/// extracting vertex blend weights (`Usage=1 BLENDWEIGHT`) and all texture-coordinate channels
/// (`Usage=5, UsageIndex=0..=3`) required by all 10 `BTB_Diffuse*.fx` shaders.
fn parse_decl_data(
    tokens: &[XToken],
    start: usize,
    vert_base: usize,
    mesh: &mut XMesh,
) -> Result<usize> {
    let mut s = ScalarStream::new(tokens, start);
    let Some(n_elems) = s.next_u32() else {
        return Ok(skip_to_cbrace(tokens, start));
    };
    let n_elems = n_elems as usize;
    if n_elems > 64 {
        return Err(FormatError::InvalidData {
            context: "xfile.decl_data",
            detail: format!("implausible DeclData element count {n_elems}"),
        });
    }

    struct Elem {
        dwords: usize,
        usage: u32,
        usage_idx: u32,
        offset_dwords: usize,
    }
    let mut elems = Vec::with_capacity(n_elems);
    let mut stride_dwords = 0usize;
    for _ in 0..n_elems {
        let decl_type = s.req_u32("xfile.decl_data")?;
        let _method = s.req_u32("xfile.decl_data")?;
        let usage = s.req_u32("xfile.decl_data")?;
        let usage_idx = s.req_u32("xfile.decl_data")?;
        let dwords = match decl_type {
            // 4-byte D3DDECLTYPE values: FLOAT1, D3DCOLOR, UBYTE4, SHORT2, UBYTE4N, SHORT2N,
            // USHORT2N, UDEC3, DEC3N, FLOAT16_2
            0 | 4 | 5 | 6 | 8 | 9 | 11 | 13 | 14 | 15 => 1,
            // 8-byte D3DDECLTYPE values: FLOAT2, SHORT4, SHORT4N, USHORT4N, FLOAT16_4
            1 | 7 | 10 | 12 | 16 => 2,
            // 12-byte D3DDECLTYPE value: FLOAT3
            2 => 3,
            // 16-byte D3DDECLTYPE value: FLOAT4
            3 => 4,
            // D3DDECLTYPE_UNUSED (17) or unknown
            _ => 0,
        };
        elems.push(Elem {
            dwords,
            usage,
            usage_idx,
            offset_dwords: stride_dwords,
        });
        stride_dwords += dwords;
    }

    let n_dwords = s.req_u32("xfile.decl_data")? as usize;
    if stride_dwords > 0 && n_dwords >= stride_dwords {
        let mut raw = Vec::with_capacity(n_dwords.min(4096));
        for _ in 0..n_dwords {
            raw.push(s.req_u32("xfile.decl_data")?);
        }
        let n_verts = raw.len() / stride_dwords;
        for elem in &elems {
            if elem.usage == 1 && elem.dwords >= 1 {
                // D3DDECLUSAGE_BLENDWEIGHT -> f32 blend factor in [0..1]
                if mesh.blend_weights.len() < vert_base {
                    mesh.blend_weights.resize(vert_base, 0.0);
                } else if mesh.blend_weights.len() > vert_base {
                    mesh.blend_weights.truncate(vert_base);
                }
                mesh.blend_weights.reserve(n_verts);
                for v in 0..n_verts {
                    let w = f32::from_bits(raw[v * stride_dwords + elem.offset_dwords]);
                    mesh.blend_weights.push(w.clamp(0.0, 1.0));
                }
            } else if elem.usage == 5 && elem.dwords >= 2 {
                let read_uv = |v: usize| {
                    let base = v * stride_dwords + elem.offset_dwords;
                    [f32::from_bits(raw[base]), f32::from_bits(raw[base + 1])]
                };
                match elem.usage_idx {
                    0 if mesh.uv0.len() <= vert_base => {
                        if mesh.uv0.len() < vert_base {
                            mesh.uv0.resize(vert_base, [0.0, 0.0]);
                        }
                        mesh.uv0.reserve(n_verts);
                        for v in 0..n_verts {
                            mesh.uv0.push(read_uv(v));
                        }
                    }
                    1 => write_uv_channel(&mut mesh.uv1, &mesh.uv0, vert_base, n_verts, read_uv),
                    2 => write_uv_channel(&mut mesh.uv2, &mesh.uv0, vert_base, n_verts, read_uv),
                    3 => write_uv_channel(&mut mesh.uv3, &mesh.uv0, vert_base, n_verts, read_uv),
                    _ => {}
                }
            } else if (elem.usage == 6 || elem.usage == 7) && elem.dwords >= 3 {
                // `D3DDECLUSAGE_TANGENT (6)` / `D3DDECLUSAGE_BINORMAL (7)` declared by
                // `RX_CONTENT/COMMON/FX/BTB_DiffuseBump*.fx`.
                let dst = if elem.usage == 6 {
                    &mut mesh.tangents
                } else {
                    &mut mesh.binormals
                };
                if dst.len() < vert_base {
                    dst.resize(vert_base, [0.0, 0.0, 0.0]);
                } else if dst.len() > vert_base {
                    dst.truncate(vert_base);
                }
                dst.reserve(n_verts);
                for v in 0..n_verts {
                    let base = v * stride_dwords + elem.offset_dwords;
                    dst.push([
                        f32::from_bits(raw[base]),
                        f32::from_bits(raw[base + 1]),
                        f32::from_bits(raw[base + 2]),
                    ]);
                }
            }
        }
    }

    Ok(skip_to_cbrace(tokens, s.finish_token()))
}

/// Decodes D3D9 `FVFData` (`dwFVF`, `nDWords`, `DWORD[nDWords]`) carrying 1..=3 extra UV sets
/// (`dwFVF` codes `0x102`, `0x202`, `0x302` in BTB `.x` meshes) into `uv1`..`uv3`.
fn parse_fvf_data(
    tokens: &[XToken],
    start: usize,
    vert_base: usize,
    mesh: &mut XMesh,
) -> Result<usize> {
    let mut s = ScalarStream::new(tokens, start);
    let Some(fvf) = s.next_u32() else {
        return Ok(skip_to_cbrace(tokens, start));
    };
    let n_dwords = s.req_u32("xfile.fvf_data")? as usize;
    let tex_count = ((fvf & 0x0f00) >> 8) as usize;
    if tex_count >= 1 && n_dwords >= tex_count * 2 {
        let stride = tex_count * 2;
        let mut raw = Vec::with_capacity(n_dwords.min(4096));
        for _ in 0..n_dwords {
            raw.push(s.req_u32("xfile.fvf_data")?);
        }
        let n_verts = raw.len() / stride;
        for set_idx in 0..tex_count.min(3) {
            let uv_off = set_idx * 2;
            let read_uv = |v: usize| {
                let base = v * stride + uv_off;
                [f32::from_bits(raw[base]), f32::from_bits(raw[base + 1])]
            };
            match set_idx {
                0 if mesh.uv1.len() <= vert_base => {
                    write_uv_channel(&mut mesh.uv1, &mesh.uv0, vert_base, n_verts, read_uv);
                }
                1 if mesh.uv2.len() <= vert_base => {
                    write_uv_channel(&mut mesh.uv2, &mesh.uv0, vert_base, n_verts, read_uv);
                }
                2 if mesh.uv3.len() <= vert_base => {
                    write_uv_channel(&mut mesh.uv3, &mesh.uv0, vert_base, n_verts, read_uv);
                }
                _ => {}
            }
        }
    }
    Ok(skip_to_cbrace(tokens, s.finish_token()))
}

fn skip_to_cbrace(tokens: &[XToken], mut i: usize) -> usize {
    let mut depth = 1usize;
    while i < tokens.len() {
        match tokens[i] {
            XToken::OBrace => depth += 1,
            XToken::CBrace => {
                depth -= 1;
                if depth == 0 {
                    return i + 1;
                }
            }
            _ => {}
        }
        i += 1;
    }
    i
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_synthetic_xform_and_rejects_bad_x_magic() {
        let mut xf = Vec::new();
        for v in [
            1.0f32, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 10.0, 20.0, 30.0, 1.0,
        ] {
            xf.extend_from_slice(&v.to_le_bytes());
        }
        let mats = parse_xforms(&xf).unwrap();
        assert_eq!(mats.len(), 1);
        assert!((mats[0][12] - 10.0).abs() < 1e-6);
        assert!(matches!(
            XMesh::parse(b"NOT_XOF_HEADER_0000"),
            Err(FormatError::InvalidMagic { .. })
        ));
    }

    fn push_x_name(b: &mut Vec<u8>, s: &str) {
        b.extend(1u16.to_le_bytes());
        b.extend((s.len() as u32).to_le_bytes());
        b.extend_from_slice(s.as_bytes());
    }

    fn push_x_int_list(b: &mut Vec<u8>, vals: &[u32]) {
        b.extend(6u16.to_le_bytes());
        b.extend((vals.len() as u32).to_le_bytes());
        for &v in vals {
            b.extend(v.to_le_bytes());
        }
    }

    fn push_x_float_list(b: &mut Vec<u8>, vals: &[f32]) {
        b.extend(7u16.to_le_bytes());
        b.extend((vals.len() as u32).to_le_bytes());
        for &v in vals {
            b.extend(v.to_le_bytes());
        }
    }

    #[test]
    fn fast_s6_1_decodes_all_four_uv_channels_from_decl_data_and_fvf_data() {
        // 1. DeclData with BLENDWEIGHT + TEXCOORD1 + TEXCOORD2 + TEXCOORD3 alongside MeshTextureCoords (TEXCOORD0)
        let mut b = b"xof 0303bin 0032".to_vec();
        push_x_name(&mut b, "Mesh");
        b.extend(10u16.to_le_bytes());
        push_x_int_list(&mut b, &[3]);
        push_x_float_list(&mut b, &[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0]);
        push_x_int_list(&mut b, &[1, 3, 0, 1, 2]);

        push_x_name(&mut b, "MeshTextureCoords");
        b.extend(10u16.to_le_bytes());
        push_x_int_list(&mut b, &[3]);
        push_x_float_list(&mut b, &[0.01, 0.02, 0.03, 0.04, 0.05, 0.06]);
        b.extend(11u16.to_le_bytes());

        push_x_name(&mut b, "DeclData");
        b.extend(10u16.to_le_bytes());
        // 4 elements: BLENDWEIGHT(type=0,usage=1,idx=0), TEXCOORD1..3(type=1,usage=5,idx=1..3)
        let mut decl_ints = vec![
            4u32,
            0, 0, 1, 0,
            1, 0, 5, 1,
            1, 0, 5, 2,
            1, 0, 5, 3,
            3 * 7, // 3 verts * 7 dwords/vert
        ];
        for v in 0..3u32 {
            let vf = v as f32;
            let vals = [
                0.25 * (vf + 1.0),          // blend
                1.0 + vf, 1.5 + vf,         // uv1
                2.0 + vf, 2.5 + vf,         // uv2
                3.0 + vf, 3.5 + vf,         // uv3
            ];
            decl_ints.extend(vals.into_iter().map(f32::to_bits));
        }
        push_x_int_list(&mut b, &decl_ints);
        b.extend(11u16.to_le_bytes());
        b.extend(11u16.to_le_bytes());

        let m_decl = XMesh::parse(&b).expect("parse 4-UV DeclData .x");
        assert_eq!(m_decl.uv0, vec![[0.01, 0.02], [0.03, 0.04], [0.05, 0.06]]);
        assert_eq!(m_decl.uv1, vec![[1.0, 1.5], [2.0, 2.5], [3.0, 3.5]]);
        assert_eq!(m_decl.uv2, vec![[2.0, 2.5], [3.0, 3.5], [4.0, 4.5]]);
        assert_eq!(m_decl.uv3, vec![[3.0, 3.5], [4.0, 4.5], [5.0, 5.5]]);
        assert_eq!(m_decl.blend_weights, vec![0.25, 0.5, 0.75]);

        // 2. FVFData with dwFVF = 0x302 (3 extra UV sets -> uv1, uv2, uv3)
        let mut f = b"xof 0303bin 0032".to_vec();
        push_x_name(&mut f, "Mesh");
        f.extend(10u16.to_le_bytes());
        push_x_int_list(&mut f, &[3]);
        push_x_float_list(&mut f, &[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0]);
        push_x_int_list(&mut f, &[1, 3, 0, 1, 2]);

        push_x_name(&mut f, "MeshTextureCoords");
        f.extend(10u16.to_le_bytes());
        push_x_int_list(&mut f, &[3]);
        push_x_float_list(&mut f, &[0.1, 0.2, 0.3, 0.4, 0.5, 0.6]);
        f.extend(11u16.to_le_bytes());

        push_x_name(&mut f, "FVFData");
        f.extend(10u16.to_le_bytes());
        let mut fvf_ints = vec![0x302u32, 3 * 6];
        for v in 0..3u32 {
            let vf = v as f32;
            let vals = [
                10.0 + vf, 10.5 + vf, // extra set 0 -> uv1
                20.0 + vf, 20.5 + vf, // extra set 1 -> uv2
                30.0 + vf, 30.5 + vf, // extra set 2 -> uv3
            ];
            fvf_ints.extend(vals.into_iter().map(f32::to_bits));
        }
        push_x_int_list(&mut f, &fvf_ints);
        f.extend(11u16.to_le_bytes());
        f.extend(11u16.to_le_bytes());

        let m_fvf = XMesh::parse(&f).expect("parse 4-UV FVFData .x");
        assert_eq!(m_fvf.uv0, vec![[0.1, 0.2], [0.3, 0.4], [0.5, 0.6]]);
        assert_eq!(m_fvf.uv1, vec![[10.0, 10.5], [11.0, 11.5], [12.0, 12.5]]);
        assert_eq!(m_fvf.uv2, vec![[20.0, 20.5], [21.0, 21.5], [22.0, 22.5]]);
        assert_eq!(m_fvf.uv3, vec![[30.0, 30.5], [31.0, 31.5], [32.0, 32.5]]);
    }
}
