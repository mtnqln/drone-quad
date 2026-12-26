"""Check chassis/bench/limits.yaml. Standard library plus PyYAML."""
import copy
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
LIMITS = Path(__file__).resolve().parent / "limits.yaml"
sys.path.append(str(ROOT / "chassis" / "commun"))
from drones import drones
DRONES = tuple(drones())
GROUPS = {"strength", "landing", "vibration", "mass",
          "clearance", "print", "modules", "assembly"}
STATUSES = {"mesure", "calcule", "exigence", "hypothese", "a_definir"}
COMPARISONS = {"<=", ">=", "in"}
UNITS = {"-", "mm", "mm2", "mm3", "mm3/s", "g", "N", "N·m",
         "Hz", "°C", "deg", "%", "m/s"}
PROOFS = {"calculation", "print", "real test"}
# A motor version changes the mount, so it may have its own value for these limits only, see README.md
VERSION_LIMITS = {"assembly.motor_hole_patterns", "assembly.motor_max_diameter", "assembly.motor_screw_torque"}
FIELDS = ("id", "group", "rule", "value", "comparison",
          "unit", "status", "source", "proof")


def is_number(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool)


def check_value(value, comparison, where, errors):
    if not isinstance(value, dict):
        errors.append(f"{where}: value must map each drone to a value")
        return
    for drone in DRONES:
        if drone not in value:
            errors.append(f"{where}: value missing {drone}")
            continue
        v = value[drone]
        if comparison == "in":
            if not isinstance(v, list) or not v:
                errors.append(f"{where}: {drone} value for 'in' must be a non-empty list")
        elif is_number(v):
            continue
        elif isinstance(v, list) and v and all(is_number(x) for x in v):
            continue
        else:
            errors.append(f"{where}: {drone} value must be a number or a list of numbers")


def check_versions(item, where, errors):
    versions = item["versions"]
    if item.get("id") not in VERSION_LIMITS:
        errors.append(f"{where}: this limit cannot change with the motor version")
    elif not isinstance(versions, dict) or not versions:
        errors.append(f"{where}: versions must map drone/version to a value")
    else:
        for key, v in versions.items():
            drone, _, name = str(key).partition("/")
            if drone not in DRONES or not name:
                errors.append(f"{where}: unknown version {key!r}, expected drone/version")
            check_value({d: v for d in DRONES}, item.get("comparison"), f"{where} {key}", errors)
            if item["id"] == "assembly.motor_screw_torque" and is_number(v) and v > (item.get("value") or {}).get(drone, 0):
                errors.append(f"{where}: {key} is above the limit of the drone")


def check_sources(source, where, errors, root):
    items = source if isinstance(source, list) else [source]
    if not items or any(not isinstance(s, dict) for s in items):
        errors.append(f"{where}: source must be a file/section map or a list of them")
        return
    for s in items:
        file = s.get("file")
        section = s.get("section")
        if not isinstance(file, str) or not file.strip():
            errors.append(f"{where}: source file missing")
        else:
            path = root / file
            if not path.is_file():
                errors.append(f"{where}: source file does not exist: {file}")
        if not isinstance(section, str) or not section.strip():
            errors.append(f"{where}: source section missing for {file}")


def validate_doc(doc, root=ROOT):
    errors = []
    if not isinstance(doc, dict):
        return ["document must be a mapping"]
    limits = doc.get("limits")
    if not isinstance(limits, list) or not limits:
        return ["limits must be a non-empty list"]
    seen = set()
    for i, item in enumerate(limits):
        where = f"limits[{i}]"
        if not isinstance(item, dict):
            errors.append(f"{where}: entry must be a mapping")
            continue
        if isinstance(item.get("id"), str) and item["id"]:
            where = f"{item['id']}"
        for field in FIELDS:
            if field not in item:
                errors.append(f"{where}: missing field {field}")
        ident = item.get("id")
        if not isinstance(ident, str) or not ident.strip():
            errors.append(f"{where}: id must be a non-empty string")
        elif ident in seen:
            errors.append(f"{where}: duplicate id")
        else:
            seen.add(ident)
        if item.get("group") not in GROUPS:
            errors.append(f"{where}: unknown group {item.get('group')!r}")
        if not isinstance(item.get("rule"), str) or not item["rule"].strip():
            errors.append(f"{where}: rule must be a non-empty string")
        if item.get("comparison") not in COMPARISONS:
            errors.append(f"{where}: unknown comparison {item.get('comparison')!r}")
        if item.get("unit") not in UNITS:
            errors.append(f"{where}: unknown unit {item.get('unit')!r}")
        if item.get("status") not in STATUSES:
            errors.append(f"{where}: unknown status {item.get('status')!r}")
        if item.get("proof") not in PROOFS:
            errors.append(f"{where}: unknown proof {item.get('proof')!r}")
        if "versions" in item:
            check_versions(item, where, errors)
        if "source" in item:
            check_sources(item["source"], where, errors, root)
        if item.get("status") == "a_definir":
            if item.get("value") is not None:
                errors.append(f"{where}: a_definir entry must have value null")
        elif "value" in item:
            if item["value"] is None:
                errors.append(f"{where}: only a_definir entries may have value null")
            elif item.get("comparison") in COMPARISONS:
                check_value(item["value"], item["comparison"], where, errors)

    reference = doc.get("reference", [])
    if not isinstance(reference, list):
        errors.append("reference must be a list")
    else:
        for i, item in enumerate(reference):
            where = f"reference[{i}]"
            if not isinstance(item, dict):
                errors.append(f"{where}: entry must be a mapping")
                continue
            if isinstance(item.get("id"), str) and item["id"]:
                where = item["id"]
            for field in ("id", "what", "value", "unit", "source"):
                if field not in item:
                    errors.append(f"{where}: missing field {field}")
            ident = item.get("id")
            if not isinstance(ident, str) or not ident.strip():
                errors.append(f"{where}: id must be a non-empty string")
            elif ident in seen:
                errors.append(f"{where}: duplicate id")
            else:
                seen.add(ident)
            if item.get("unit") not in UNITS:
                errors.append(f"{where}: unknown unit {item.get('unit')!r}")
            if "source" in item:
                check_sources(item["source"], where, errors, root)
            if "value" in item and item.get("unit") in UNITS:
                check_value(item["value"], ">=", where, errors)
    return errors


def self_test(doc):
    def case(name, change):
        bad = copy.deepcopy(doc)
        change(bad)
        errors = validate_doc(bad)
        if errors:
            print(f"REFUSED {name}: {errors[0]}")
            return True
        print(f"NOT REFUSED {name}")
        return False

    cases = [
        ("duplicate id", lambda d: find_in(d, "strength.material_around_module_holes").update(id="strength.min_safety_factor")),
        ("missing field", lambda d: find_in(d, "strength.material_around_module_holes").pop("rule")),
        ("unknown group", lambda d: find_in(d, "strength.material_around_module_holes").update(group="other")),
        ("unknown status", lambda d: find_in(d, "strength.material_around_module_holes").update(status="ok")),
        ("unknown unit", lambda d: find_in(d, "strength.material_around_module_holes").update(unit="inch")),
        ("unknown comparison", lambda d: find_in(d, "strength.material_around_module_holes").update(comparison="==")),
        ("unknown proof", lambda d: find_in(d, "strength.material_around_module_holes").update(proof="guess")),
        ("missing source file", lambda d: find_in(d, "strength.material_around_module_holes")["source"][0].update(file="missing/file.md")),
        ("empty source section", lambda d: find_in(d, "strength.material_around_module_holes")["source"][0].update(section="")),
        ("a_definir has a value", lambda d: find_in(d, "vibration.min_mode_separation").update(value={"grand-drone": 2.0, "petit-drone": 2.0})),
        ("non a_definir null value", lambda d: find_in(d, "strength.material_around_module_holes").update(value=None)),
        ("value missing a drone", lambda d: find_in(d, "strength.material_around_module_holes")["value"].pop("petit-drone")),
        ("version on another limit", lambda d: find_in(d, "print.max_flow").update(versions={"petit-drone/25xx": 99})),
        ("version of an unknown drone", lambda d: find_in(d, "assembly.motor_max_diameter").update(versions={"other/25xx": 32})),
        ("version with a higher torque", lambda d: find_in(d, "assembly.motor_screw_torque").update(versions={"petit-drone/20xx": 0.2})),
        ("version without a value", lambda d: find_in(d, "assembly.motor_max_diameter").update(versions={"petit-drone/25xx": None})),
        ("in with scalar value", lambda d: find_in(d, "modules.hole_pattern").update(value={"grand-drone": 70, "petit-drone": 70})),
    ]
    print(f"SELF-TEST {len(cases)} broken examples")
    ok = all([case(n, f) for n, f in cases])
    print("SELF-TEST", "TOUT OK" if ok else "ECHEC")
    return ok


def find_in(doc, ident):
    return next(x for x in doc["limits"] if x["id"] == ident)


def main():
    if not LIMITS.is_file():
        print(f"ERROR limits file not found: {LIMITS}")
        return 1
    try:
        doc = yaml.safe_load(LIMITS.read_text())
    except yaml.YAMLError as exc:
        print(f"ERROR YAML: {exc}")
        return 1
    if "--self-test" in sys.argv[1:]:
        errors = validate_doc(doc)
        if errors:
            for e in errors:
                print("ERROR", e)
            print("SELF-TEST ECHEC: limits.yaml is not valid")
            return 1
        return 0 if self_test(doc) else 1
    errors = validate_doc(doc)
    if errors:
        for e in errors:
            print("ERROR", e)
        print(f"ECHEC {len(errors)} error(s)")
        return 1
    print(f"OK {len(doc['limits'])} limits, {len(doc.get('reference', []))} reference entries")
    return 0


if __name__ == "__main__":
    sys.exit(main())
