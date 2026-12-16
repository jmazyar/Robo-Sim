fn main() {
    // Give the Windows executable its icon and details.
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("windows") {
        println!("cargo:rerun-if-changed=../../assets/app_icon.ico");
        let mut resource = winresource::WindowsResource::new();
        resource
            .set_icon("../../assets/app_icon.ico")
            .set("ProductName", "Robo-Sim")
            .set("FileDescription", "Robo-Sim")
            .set("OriginalFilename", "robo-sim.exe");
        if let Err(error) = resource.compile() {
            // Cross-compiling without a resource compiler still produces a working app.
            if cfg!(windows) {
                panic!("could not embed Windows resources: {error}");
            }
            println!("cargo:warning=Windows resources were not embedded: {error}");
        }
    }
}
