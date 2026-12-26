use std::env;
use std::path::PathBuf;

fn main() {
    println!("cargo:rerun-if-env-changed=WEBOTS_HOME");

    let webots_home = env::var("WEBOTS_HOME").expect(
        "la variable d'environnement WEBOTS_HOME doit contenir le dossier \
         d'installation de Webots (par exemple C:\\Program Files\\Webots)",
    );
    let controller_lib_dir = PathBuf::from(webots_home).join("lib").join("controller");

    println!(
        "cargo:rustc-link-search=native={}",
        controller_lib_dir.display()
    );
    println!("cargo:rustc-link-lib=dylib=Controller");
}
