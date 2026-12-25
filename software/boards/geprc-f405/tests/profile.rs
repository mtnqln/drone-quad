use firmware::profile::{self, Settings, CURRENT, DRONE, DRONE_NAME, GRAND_DRONE, PETIT_DRONE};
use std::fs;
use std::path::PathBuf;

fn interface(relative: &str) -> String {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../../partage/interfaces")
        .join(relative);
    fs::read_to_string(&path).unwrap_or_else(|e| panic!("cannot read {}: {e}", path.display()))
}

/// One inline YAML mapping `key: { ... }`, found on its own line.
fn entry<'a>(text: &'a str, key: &str) -> &'a str {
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

fn frequency(text: &str) -> f32 {
    let spec = entry(text, "filtre_coupe_bande");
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
    let other = interface(&format!("{relative}.yaml"));
    let headings = other
        .lines()
        .filter(|line| line.trim() == format!("{section}:"))
        .count();
    assert_eq!(headings, 1, "section {section} in {relative}.yaml");
    number(field(entry(&other, key), "valeur"))
}

fn yaml_settings(relative: &str, name: &'static str) -> Settings {
    let text = interface(relative);
    Settings {
        name,
        gaz_descente: number(field(entry(&text, "gaz_descente"), "valeur")),
        drag: number(field(entry(&text, "drag_over_mass"), "valeur")),
        frequence: frequency(&text),
    }
}

#[test]
fn profiles_match_published_interfaces() {
    let grand = yaml_settings("software.yaml", "grand-drone");
    let petit = yaml_settings("petit-drone/software.yaml", "petit-drone");
    assert_eq!(GRAND_DRONE, grand);
    assert_eq!(PETIT_DRONE, petit);
}

#[test]
fn current_profile_follows_the_selected_feature() {
    let selected = if cfg!(feature = "grand-drone") {
        GRAND_DRONE
    } else {
        PETIT_DRONE
    };
    assert_eq!(CURRENT, selected);
    assert_eq!(DRONE, CURRENT.name);
    assert_eq!(std::str::from_utf8(&DRONE_NAME).unwrap(), CURRENT.name);
}

#[test]
fn kernel_profile_uses_current_settings_and_no_speed_band() {
    let angles = [0.01, -0.02, 0.03];
    let p = profile::profil(angles);
    assert_eq!(p.angles, angles);
    assert_eq!(p.gaz_descente, CURRENT.gaz_descente);
    assert_eq!(p.drag, CURRENT.drag);
    assert_eq!(p.frequence, CURRENT.frequence);
    assert!(p.bande.is_none());
}
