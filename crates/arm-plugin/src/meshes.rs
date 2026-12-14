//! Binary STL mesh importer for the FANUC M-10iA visual link meshes (BSD-licensed from
//! `moveit_resources_fanuc_description`), plus procedural PBR fallback geometry if STL files
//! are absent. Meshes are uploaded once (`static_geometry: true`) for zero per-frame GPU churn.

use anyhow::{bail, ensure, Context, Result};
use axiom_animation::{
    AlphaMode, Asset, Bone, Material, PbrMaterial, Skeleton, SkinnedVertex, Trs, Vertex,
};
use glam::{Mat4, Vec2, Vec3};
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// Prepared static mesh ready to submit in `RenderFrame::meshes`.
#[derive(Clone)]
pub struct PreparedLinkMesh {
    pub asset: Arc<Asset>,
    pub vertices: Arc<Vec<SkinnedVertex>>,
    pub surface: axiom_core::RenderSurface,
}

/// All 7 FANUC M-10iA link meshes (`base_link`, `link_1`..`link_6`) plus gripper housing.
#[derive(Clone)]
pub struct RobotMeshSet {
    pub links: [Option<PreparedLinkMesh>; 7],
    pub loaded_stl_count: usize,
}

struct LinkStyle {
    file: &'static str,
    color: [f32; 4],
    metallic: f32,
    roughness: f32,
}

const FANUC_LINK_STYLES: [LinkStyle; 7] = [
    LinkStyle {
        file: "base_link.stl",
        color: [0.22, 0.24, 0.27, 1.0],
        metallic: 0.55,
        roughness: 0.45,
    },
    LinkStyle {
        file: "link_1.stl",
        color: [0.95, 0.72, 0.08, 1.0],
        metallic: 0.22,
        roughness: 0.30,
    },
    LinkStyle {
        file: "link_2.stl",
        color: [0.95, 0.72, 0.08, 1.0],
        metallic: 0.22,
        roughness: 0.30,
    },
    LinkStyle {
        file: "link_3.stl",
        color: [0.95, 0.72, 0.08, 1.0],
        metallic: 0.22,
        roughness: 0.30,
    },
    LinkStyle {
        file: "link_4.stl",
        color: [0.95, 0.72, 0.08, 1.0],
        metallic: 0.22,
        roughness: 0.30,
    },
    LinkStyle {
        file: "link_5.stl",
        color: [0.95, 0.72, 0.08, 1.0],
        metallic: 0.22,
        roughness: 0.30,
    },
    LinkStyle {
        file: "link_6.stl",
        color: [0.16, 0.18, 0.21, 1.0],
        metallic: 0.85,
        roughness: 0.25,
    },
];

impl RobotMeshSet {
    /// Discover and load FANUC M-10iA STL files from `content/arm-cell/meshes/` (or beside exe).
    /// Any missing STL falls back cleanly to stylized articulated link primitives in `extract()`.
    pub fn load_default() -> Self {
        let search_dirs = candidate_mesh_dirs();
        let mut links: [Option<PreparedLinkMesh>; 7] = Default::default();
        let mut loaded_stl_count = 0;

        for (i, style) in FANUC_LINK_STYLES.iter().enumerate() {
            for dir in &search_dirs {
                let path = dir.join(style.file);
                if path.is_file() {
                    match load_binary_stl(
                        &path,
                        &format!("fanuc/{}", style.file),
                        style.color,
                        style.metallic,
                        style.roughness,
                    ) {
                        Ok(mesh) => {
                            links[i] = Some(mesh);
                            loaded_stl_count += 1;
                            break;
                        }
                        Err(err) => {
                            eprintln!("arm-plugin: failed to load {}: {err:#}", path.display());
                        }
                    }
                }
            }
        }

        Self {
            links,
            loaded_stl_count,
        }
    }
}

fn candidate_mesh_dirs() -> Vec<PathBuf> {
    let mut dirs = vec![
        PathBuf::from("content/arm-cell/meshes"),
        PathBuf::from("meshes"),
    ];
    if let Ok(exe) = std::env::current_exe() {
        if let Some(parent) = exe.parent() {
            dirs.push(parent.join("content/arm-cell/meshes"));
            dirs.push(parent.join("../../content/arm-cell/meshes"));
        }
    }
    dirs
}

/// Parse a standard binary STL file into an `axiom_animation::Asset` + `Vec<SkinnedVertex>`.
pub fn load_binary_stl(
    path: &Path,
    asset_key: &str,
    color: [f32; 4],
    metallic: f32,
    roughness: f32,
) -> Result<PreparedLinkMesh> {
    let bytes = std::fs::read(path).with_context(|| format!("read {}", path.display()))?;
    ensure!(bytes.len() >= 84, "STL file too short: {}", path.display());

    let tri_count = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
    let expected = 84 + tri_count * 50;
    if bytes.len() < expected || tri_count == 0 {
        bail!(
            "unsupported or malformed STL (expected >= {expected} bytes for {tri_count} tris, got {})",
            bytes.len()
        );
    }

    let mut vertices = Vec::with_capacity(tri_count * 3);
    let mut skinned = Vec::with_capacity(tri_count * 3);
    let mut indices = Vec::with_capacity(tri_count * 3);

    for t in 0..tri_count {
        let base = 84 + t * 50;
        let read_vec3 = |off: usize| -> Vec3 {
            let x = f32::from_le_bytes(bytes[off..off + 4].try_into().unwrap());
            let y = f32::from_le_bytes(bytes[off + 4..off + 8].try_into().unwrap());
            let z = f32::from_le_bytes(bytes[off + 8..off + 12].try_into().unwrap());
            Vec3::new(x, y, z)
        };
        let hdr_n = read_vec3(base);
        let v0 = read_vec3(base + 12);
        let v1 = read_vec3(base + 24);
        let v2 = read_vec3(base + 36);
        if !(v0.is_finite() && v1.is_finite() && v2.is_finite()) {
            continue;
        }

        let cross = (v1 - v0).cross(v2 - v0);
        if cross.length_squared() < 1e-12 {
            continue;
        }
        let n = cross.normalize();
        let normal = if hdr_n.is_finite() && hdr_n.length_squared() > 0.25 && n.dot(hdr_n) < 0.0 {
            -n
        } else {
            n
        };

        let helper = if normal.y.abs() < 0.9 { Vec3::Y } else { Vec3::X };
        let t_dir = normal.cross(helper).normalize_or(Vec3::X);
        let tangent = [t_dir.x, t_dir.y, t_dir.z, 1.0];

        let pts = if cross.dot(normal) < 0.0 {
            [v0, v2, v1]
        } else {
            [v0, v1, v2]
        };

        for p in pts {
            let idx = vertices.len() as u32;
            indices.push(idx);
            vertices.push(Vertex {
                position: p,
                normal,
                uv: Vec2::ZERO,
                tangent,
                uv1: Vec2::ZERO,
                joints: [0; 4],
                weights: [1.0, 0.0, 0.0, 0.0],
                sdef: None,
                dual_quaternion: false,
            });
            skinned.push(SkinnedVertex {
                position: p,
                normal,
                uv: Vec2::ZERO,
                tangent,
                uv1: Vec2::ZERO,
            });
        }
    }

    ensure!(!indices.is_empty(), "STL produced zero valid triangles");

    let asset = Asset {
        key: asset_key.to_string(),
        skeleton: Skeleton {
            bones: vec![Bone {
                id: "root".into(),
                aliases: vec![],
                parent: None,
                rest: Trs::default(),
                inverse_bind: Mat4::IDENTITY,
            }],
        }
        .compile()?,
        vertices,
        indices: indices.clone(),
        materials: vec![Material {
            id: "fanuc_enamel".into(),
            name: None,
            first_index: 0,
            index_count: indices.len() as u32,
            color,
            texture: None,
            double_sided: false,
            alpha: AlphaMode::Opaque,
            groups: vec![],
            pbr: PbrMaterial {
                metallic_factor: metallic,
                roughness_factor: roughness,
                has_pbr_factors: true,
                ..Default::default()
            },
        }],
        textures: vec![],
        clips: vec![],
        diagnostics: vec![],
        humanoid: None,
        morphs: Default::default(),
        has_skin: false,
    };
    asset.validate()?;

    Ok(PreparedLinkMesh {
        asset: Arc::new(asset),
        vertices: Arc::new(skinned),
        surface: axiom_core::RenderSurface {
            metallic,
            smoothness: (1.0 - roughness).clamp(0.05, 0.95),
        },
    })
}
