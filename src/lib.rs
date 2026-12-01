//! Producer: from a robot's CAD assembly to what to buy to build it.
//!
//! The analysis is ordinary Rust with no browser in it, so it builds and is
//! tested on the host (`cargo test`). The wasm build adds `analyze`, and the
//! `Analyzer` it leaves behind to run the analysis again with other options:
//! that is the whole surface the page sees.

pub mod analyze;
pub mod fasten;
pub mod geom;
pub mod mesh;
pub mod metric;
pub mod model;
pub mod room;
pub mod scope;
pub mod step;

#[cfg(target_arch = "wasm32")]
mod wasm {
    use wasm_bindgen::prelude::*;

    /// Install the panic hook at module init so a panic surfaces as a readable
    /// console error with a stack, rather than a bare `unreachable`.
    #[wasm_bindgen(start)]
    pub fn start() {
        console_error_panic_hook::set_once();
    }

    /// Everything worked out from one STEP file. Free it once the meshes have
    /// been copied out: it holds them all.
    #[wasm_bindgen]
    pub struct Analysis {
        report: String,
        meshes: Vec<crate::mesh::Mesh>,
        session: Option<crate::analyze::Session>,
    }

    /// A parsed assembly, to analyse again with other options -- what to
    /// buy, chosen hardware -- without parsing or meshing it again.
    #[wasm_bindgen]
    pub struct Analyzer {
        session: crate::analyze::Session,
    }

    #[wasm_bindgen]
    impl Analyzer {
        /// The report as JSON for `options` (see `scope::Options`).
        pub fn report(&self, options: &str) -> Result<String, JsError> {
            let options = parse_options(options)?;
            serde_json::to_string(&self.session.report(&options)).map_err(|e| JsError::new(&e.to_string()))
        }
    }

    #[wasm_bindgen]
    impl Analysis {
        /// The report as JSON -- see `analyze::Report`, mirrored by
        /// `www/src/report.ts`.
        pub fn report(&self) -> String {
            self.report.clone()
        }
        /// Take the parsed assembly out, to analyse again; once only.
        pub fn analyzer(&mut self) -> Result<Analyzer, JsError> {
            self.session.take().map(|session| Analyzer { session }).ok_or_else(|| JsError::new("the analyzer was already taken"))
        }
        // One mesh per distinct part, indexed by `Instance.mesh`. Each call
        // copies into a fresh typed array.
        pub fn mesh_count(&self) -> usize {
            self.meshes.len()
        }
        pub fn positions(&self, mesh: usize) -> Vec<f32> {
            self.meshes[mesh].positions.clone()
        }
        pub fn normals(&self, mesh: usize) -> Vec<f32> {
            self.meshes[mesh].normals.clone()
        }
        /// Linear RGB, one byte per channel per vertex.
        pub fn colors(&self, mesh: usize) -> Vec<u8> {
            self.meshes[mesh].colors.clone()
        }
        pub fn indices(&self, mesh: usize) -> Vec<u32> {
            self.meshes[mesh].indices.clone()
        }
        /// The part's edges: xyz per endpoint, two endpoints per segment.
        pub fn lines(&self, mesh: usize) -> Vec<f32> {
            self.meshes[mesh].lines.clone()
        }
    }

    /// Analyse the bytes of a STEP file.
    #[wasm_bindgen]
    pub fn analyze(bytes: &[u8]) -> Result<Analysis, JsError> {
        analyze_options(bytes, "{}")
    }

    #[wasm_bindgen]
    pub fn analyze_options(bytes: &[u8], options: &str) -> Result<Analysis, JsError> {
        let options = parse_options(options)?;
        let (session, meshes) = crate::analyze::open(bytes).map_err(|e| JsError::new(&e))?;
        let report = serde_json::to_string(&session.report(&options)).map_err(|e| JsError::new(&e.to_string()))?;
        Ok(Analysis { report, meshes, session: Some(session) })
    }

    fn parse_options(options: &str) -> Result<crate::scope::Options, JsError> {
        serde_json::from_str(options).map_err(|e| JsError::new(&format!("invalid analysis options: {e}")))
    }
}
