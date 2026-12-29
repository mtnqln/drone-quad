use std::{
    env, fs,
    path::{Path, PathBuf},
};

fn find_drones(interfaces_dir: &Path) -> Vec<String> {
    let mut drones = vec!["grand-drone".to_string()];
    let mut subs: Vec<String> = fs::read_dir(interfaces_dir)
        .unwrap_or_else(|e| panic!("cannot read {}: {e}", interfaces_dir.display()))
        .filter_map(|entry| {
            let entry = entry.ok()?;
            entry
                .file_type()
                .ok()?
                .is_dir()
                .then(|| entry.file_name().to_string_lossy().into_owned())
        })
        .collect();
    subs.sort();
    drones.extend(subs);
    drones
}

fn select_drone() -> String {
    let feat_grand = env::var_os("CARGO_FEATURE_GRAND_DRONE").is_some();
    let feat_petit = env::var_os("CARGO_FEATURE_PETIT_DRONE").is_some();
    if feat_grand && feat_petit {
        panic!("enable at most one drone feature, or set DRONE=<name>");
    }
    let env_drone = env::var("DRONE").ok().filter(|s| !s.is_empty());
    match (env_drone, feat_grand, feat_petit) {
        (Some(name), true, _) if name != "grand-drone" => {
            panic!("DRONE={name} conflicts with feature `grand-drone`")
        }
        (Some(name), _, true) if name != "petit-drone" => {
            panic!("DRONE={name} conflicts with feature `petit-drone`")
        }
        (Some(name), _, _) => name,
        (None, true, false) => "grand-drone".to_string(),
        (None, false, true) => "petit-drone".to_string(),
        (None, false, false) => {
            panic!("set DRONE=<name> (or enable feature `grand-drone` or `petit-drone`)")
        }
        (None, true, true) => unreachable!(),
    }
}

/// One inline YAML mapping `key: { ... }`, found on its own line.
fn inline_entry<'a>(text: &'a str, key: &str) -> &'a str {
    let mut found = None;
    for line in text.lines() {
        let line = line.trim();
        let Some(rest) = line
            .strip_prefix(key)
            .and_then(|rest| rest.strip_prefix(':'))
        else {
            continue;
        };
        assert!(found.is_none(), "duplicate key {key}");
        let inner = rest
            .trim()
            .strip_prefix('{')
            .and_then(|rest| rest.strip_suffix('}'))
            .unwrap_or_else(|| panic!("{key}: expected an inline mapping, got {line:?}"));
        found = Some(inner);
    }
    found.unwrap_or_else(|| panic!("missing key {key}"))
}

fn parse_field(raw: &str) -> (&str, &str) {
    let (key, value) = raw
        .split_once(':')
        .unwrap_or_else(|| panic!("field without a colon: {raw:?}"));
    let key = key.trim();
    assert!(!key.is_empty(), "empty field key in {raw:?}");
    (key, value.trim())
}

fn fields(inner: &str) -> Vec<(&str, &str)> {
    let mut out = Vec::new();
    let mut start = 0;
    let mut quoted = false;
    let mut depth = 0usize;
    for (i, c) in inner.char_indices() {
        match c {
            '"' => quoted = !quoted,
            '{' | '[' if !quoted => depth += 1,
            '}' | ']' if !quoted => depth = depth.checked_sub(1).expect("unbalanced mapping"),
            ',' if !quoted && depth == 0 => {
                out.push(parse_field(&inner[start..i]));
                start = i + 1;
            }
            _ => {}
        }
    }
    assert!(!quoted && depth == 0, "unclosed mapping: {inner:?}");
    out.push(parse_field(&inner[start..]));
    out
}

fn field<'a>(inner: &'a str, wanted: &str) -> &'a str {
    let mut found = None;
    for (key, value) in fields(inner) {
        assert!(!value.is_empty(), "empty value for {key}");
        if key == wanted {
            assert!(found.is_none(), "duplicate field {wanted}");
            found = Some(value);
        }
    }
    found.unwrap_or_else(|| panic!("missing field {wanted} in {inner:?}"))
}

fn text_value(raw: &str) -> &str {
    if let Some(rest) = raw.strip_prefix('"') {
        rest.strip_suffix('"')
            .unwrap_or_else(|| panic!("unterminated string: {raw:?}"))
    } else if let Some(rest) = raw.strip_prefix('\'') {
        rest.strip_suffix('\'')
            .unwrap_or_else(|| panic!("unterminated string: {raw:?}"))
    } else {
        raw
    }
}

fn number(raw: &str) -> f32 {
    let text = text_value(raw);
    let value: f32 = text
        .parse()
        .unwrap_or_else(|_| panic!("not a number: {raw:?}"));
    assert!(value.is_finite(), "non-finite number: {raw:?}");
    value
}

fn frequency(interfaces_dir: &Path, text: &str) -> f32 {
    let spec = inline_entry(text, "filtre_coupe_bande");
    let value = text_value(field(spec, "valeur"));
    if let Ok(parsed) = value.parse::<f32>() {
        assert!(parsed.is_finite(), "non-finite frequency: {value}");
        return parsed;
    }
    assert_eq!(value, "premier_mode");
    let source = text_value(field(spec, "source"));
    let (file, key) = source
        .rsplit_once('.')
        .unwrap_or_else(|| panic!("source without a key: {source:?}"));
    let (relative, section) = file
        .split_once('.')
        .unwrap_or_else(|| panic!("source without a section: {source:?}"));
    let other_path = interfaces_dir.join(format!("{relative}.yaml"));
    println!("cargo:rerun-if-changed={}", other_path.display());
    let other = fs::read_to_string(&other_path)
        .unwrap_or_else(|e| panic!("cannot read {}: {e}", other_path.display()));
    let headings = other
        .lines()
        .filter(|line| line.trim() == format!("{section}:"))
        .count();
    assert_eq!(headings, 1, "section {section} in {relative}.yaml");
    number(field(inline_entry(&other, key), "valeur"))
}

fn strip_comment(line: &str) -> &str {
    line.split('#').next().unwrap_or("")
}

fn profile_scalar<'a>(text: &'a str, key: &str) -> Option<&'a str> {
    for raw in text.lines() {
        let line = strip_comment(raw);
        if line.starts_with(' ') || line.starts_with('\t') {
            continue;
        }
        if let Some(rest) = line.strip_prefix(key).and_then(|r| r.strip_prefix(':')) {
            let val = rest.trim();
            if !val.is_empty() {
                return Some(text_value(val));
            }
        }
    }
    None
}

fn profile_section_number(text: &str, section: &str, key: &str) -> f32 {
    let mut in_section = false;
    for raw in text.lines() {
        let line = strip_comment(raw);
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        let indented = line.starts_with(' ') || line.starts_with('\t');
        if !indented {
            in_section = trimmed == format!("{section}:");
            continue;
        }
        if in_section {
            if let Some(rest) = trimmed.strip_prefix(key).and_then(|r| r.strip_prefix(':')) {
                return number(rest.trim());
            }
        }
    }
    panic!("missing {section}.{key} in profil.yaml");
}

fn drone_tag(drone: &str, profil_text: &str) -> u32 {
    if let Some(tag) = profile_scalar(profil_text, "flash_tag") {
        let bytes = tag.as_bytes();
        assert_eq!(
            bytes.len(),
            4,
            "flash_tag for {drone} must be 4 ASCII bytes, got {tag:?}"
        );
        let v = u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
        assert!(
            v != 0 && v != u32::MAX,
            "flash_tag for {drone} cannot be 0 or u32::MAX"
        );
        return v;
    }
    let mut h = 0x811c_9dc5u32;
    for b in drone.bytes() {
        h = (h ^ u32::from(b)).wrapping_mul(0x0100_0193);
    }
    if h == 0 || h == u32::MAX {
        h ^ 0x5a5a_a5a5
    } else {
        h
    }
}

fn main() {
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-env-changed=DRONE");
    println!("cargo:rerun-if-env-changed=DRONE_ROOT");

    if env::var("TARGET").unwrap() == "thumbv7em-none-eabihf" {
        println!("cargo:rustc-link-search={}", env!("CARGO_MANIFEST_DIR"));
        println!("cargo:rustc-link-arg=-Tlink.x");
    }

    let root = env::var_os("DRONE_ROOT")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../.."));
    let interfaces_dir = root.join("partage/interfaces");
    let drones = find_drones(&interfaces_dir);
    let drone = select_drone();
    assert!(
        drones.iter().any(|d| d == &drone),
        "unknown drone {drone:?} (choices: {})",
        drones.join(", ")
    );

    let sw_rel = if drone == drones[0] {
        "software.yaml".to_string()
    } else {
        format!("{drone}/software.yaml")
    };
    let sw_path = interfaces_dir.join(&sw_rel);
    let profil_path = root.join("software").join(&drone).join("profil.yaml");
    println!("cargo:rerun-if-changed={}", sw_path.display());
    println!("cargo:rerun-if-changed={}", profil_path.display());

    let sw_text = fs::read_to_string(&sw_path)
        .unwrap_or_else(|e| panic!("cannot read {}: {e}", sw_path.display()));
    let profil_text = fs::read_to_string(&profil_path)
        .unwrap_or_else(|e| panic!("cannot read {}: {e}", profil_path.display()));

    let gaz_descente = number(field(inline_entry(&sw_text, "gaz_descente"), "valeur"));
    let drag = number(field(inline_entry(&sw_text, "drag_over_mass"), "valeur"));
    let frequence = frequency(&interfaces_dir, &sw_text);

    let valid_min_v = profile_section_number(&profil_text, "batterie", "valid_min_v");
    let valid_max_v = profile_section_number(&profil_text, "batterie", "valid_max_v");
    let arm_min_v = profile_section_number(&profil_text, "batterie", "arm_min_v");
    let warn_v = profile_section_number(&profil_text, "batterie", "warn_v");
    let limit_v = profile_section_number(&profil_text, "batterie", "limit_v");
    let throttle_floor = profile_section_number(&profil_text, "batterie", "throttle_floor");
    assert!(
        valid_min_v > 0.0
            && valid_min_v < limit_v
            && limit_v < warn_v
            && warn_v < arm_min_v
            && arm_min_v < valid_max_v
            && throttle_floor > 0.2
            && throttle_floor < 1.0,
        "invalid battery limits for {drone}"
    );

    let tag = drone_tag(&drone, &profil_text);
    let name_bytes = drone.as_bytes();
    let byte_list: Vec<String> = name_bytes.iter().map(|b| format!("{b}u8")).collect();

    let generated = format!(
        "pub const CURRENT: Settings = Settings {{\n\
             name: {drone:?},\n\
             gaz_descente: {gaz_descente:?}_f32,\n\
             drag: {drag:?}_f32,\n\
             frequence: {frequence:?}_f32,\n\
         }};\n\
         \n\
         pub const BATTERY: BatteryLimits = BatteryLimits {{\n\
             valid_min_v: {valid_min_v:?}_f32,\n\
             valid_max_v: {valid_max_v:?}_f32,\n\
             arm_min_v: {arm_min_v:?}_f32,\n\
             warn_v: {warn_v:?}_f32,\n\
             limit_v: {limit_v:?}_f32,\n\
             throttle_floor: {throttle_floor:?}_f32,\n\
         }};\n\
         \n\
         pub const DRONE_TAG: u32 = {tag:#010x};\n\
         \n\
         #[used]\n\
         pub static DRONE_NAME: [u8; {len}] = [{bytes}];\n",
        len = name_bytes.len(),
        bytes = byte_list.join(", "),
    );

    let out_dir = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    fs::write(out_dir.join("drone_profile.rs"), generated).unwrap();
}
