//! Turns the model files that robot makers publish into packages for this
//! program. A package is a folder with `robot.toml`, `model.urdf`, and its
//! meshes, all in one simple format:
//!
//! - plain URDF, without xacro and without `package://`
//! - meshes as binary STL in metres

pub mod export;
pub mod import;
pub mod library;
mod mesh;
mod model;
pub mod serve;

pub use import::read;
pub use model::Model;

/// What the importer had to assume. Shown to the user.
pub type Warnings = Vec<String>;
