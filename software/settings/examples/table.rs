//! Prints every setting: `cargo run -p settings --example table`.
use settings::{Shown, TABLE};

fn main() {
    println!("| Name | Unit | Accepts | Default | Role |\n|---|---|---|---|---|");
    for s in &TABLE {
        let default = Shown(s.kind, s.default);
        println!(
            "| `{}` | {} | {} | {default} | {} |",
            s.name, s.unit, s.kind, s.help
        );
    }
}
