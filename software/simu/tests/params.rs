use std::{path::Path, process::Command};

#[test]
fn fichier_genere_a_jour() {
    let ici = Path::new(env!("CARGO_MANIFEST_DIR"));
    let sortie = Command::new("python3")
        .arg("-B")
        .arg(ici.join("reference/generer_params.py"))
        .output()
        .expect("python3 est nécessaire pour vérifier les paramètres");
    let erreur = String::from_utf8_lossy(&sortie.stderr);
    assert!(sortie.status.success(), "{erreur}");
    let depose = std::fs::read(ici.join("src/params_generes.rs")).unwrap();
    assert!(
        sortie.stdout == depose,
        "interfaces modifiées : lancer python3 -B software/simu/reference/generer_params.py --ecrire"
    );
}
