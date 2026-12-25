use drivers::arming::{Reason, ReasonSet};

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Movement {
    NoseDown,
    RollRight,
    Roll,
    Pitch,
    Yaw,
    Throttle,
    Lost,
}

use Movement::*;

impl Movement {
    pub fn prompt(self) -> &'static str {
        match self {
            NoseDown => "By hand, tilt the nose down.",
            RollRight => "By hand, roll right (right side down).",
            Roll => "Move one stick only: roll right.",
            Pitch => "Move one stick only: pitch forward.",
            Yaw => "Move one stick only: yaw left.",
            Throttle => "Raise only the throttle halfway.",
            Lost => "Turn the transmitter off.",
        }
    }

    pub fn next(self) -> Option<Self> {
        match self {
            NoseDown => Some(RollRight),
            Roll => Some(Pitch),
            Pitch => Some(Yaw),
            Yaw => Some(Throttle),
            _ => None,
        }
    }

    fn sensor(self) -> bool {
        matches!(self, NoseDown | RollRight)
    }
}

pub struct Reading {
    drone: String,
    tilt: Option<[i16; 2]>,
    sticks: Option<[i16; 4]>,
    arm_off: bool,
    good: bool,
    lost: bool,
    reasons: Vec<Reason>,
}

fn parse_reasons(block: &str) -> Option<Vec<Reason>> {
    if matches!(block, "" | "armed") {
        return None;
    }
    if block == "switch-off" {
        return Some(Vec::new());
    }
    let mut set = ReasonSet::EMPTY;
    for code in block.split(',') {
        let reason = Reason::from_code(code)?;
        set.add(reason);
    }
    Some(set.iter().collect())
}

pub fn format_reasons(reasons: &[Reason]) -> Vec<String> {
    if reasons.is_empty() {
        return vec!["Live arming status: ready to arm (arm switch is off).".to_string()];
    }
    let mut out = Vec::with_capacity(reasons.len() + 1);
    if reasons.len() == 1 {
        out.push("Arming refused (live):".to_string());
    } else {
        out.push(format!(
            "Arming refused (live, {} reasons, most important first):",
            reasons.len()
        ));
    }
    for (i, reason) in reasons.iter().enumerate() {
        let info = reason.info();
        out.push(format!(
            "  {}. [{}] {} {}",
            i + 1,
            info.code,
            info.sentence,
            info.action
        ));
    }
    out
}

fn values<const N: usize>(text: &str, limit: i16) -> Option<Option<[i16; N]>> {
    if text == "na" {
        return Some(None);
    }
    let mut nums = text.split(',');
    let mut result = [0; N];
    for n in &mut result {
        *n = nums.next()?.parse().ok()?;
        if !(-limit..=limit).contains(n) {
            return None;
        }
    }
    nums.next().is_none().then_some(Some(result))
}

impl Reading {
    pub fn parse(line: &str) -> Option<Self> {
        let mut words = line.strip_suffix('\n')?.split_ascii_whitespace();
        if words.next()? != "live" {
            return None;
        }
        let drone = words.next()?;
        if drone.is_empty()
            || !drone
                .bytes()
                .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'-')
        {
            return None;
        }
        let mut field = |key: &str| words.next()?.strip_prefix(key);
        let tilt = values(field("tilt_deg=")?, 180)?;
        values::<3>(field("gyro_dps=")?, i16::MAX)?;
        let sticks = values(field("sticks_pct=")?, 100)?;
        let arm = field("arm=")?;
        let assist = field("assist=")?;
        let link = field("link=")?;
        let failsafe = field("failsafe=")?;
        let battery = field("battery_mv=")?;
        let block = field("block=")?;
        let reasons = parse_reasons(block)?;
        let good = link == "good";
        if !matches!(arm, "0" | "1" | "na")
            || !matches!(assist, "0" | "1" | "na")
            || !matches!(link, "good" | "waiting" | "invalid" | "stale" | "failsafe")
            || !matches!(failsafe, "0" | "1")
            || (link == "failsafe") != (failsafe == "1")
            || (battery != "na" && battery.parse::<u16>().is_err())
            || good != sticks.is_some()
            || good != (arm != "na")
            || good != (assist != "na")
            || sticks.is_some_and(|s| s[3] < 0)
            || words.next().is_some()
        {
            return None;
        }
        Some(Self {
            drone: drone.to_owned(),
            tilt,
            sticks,
            arm_off: arm == "0",
            good,
            lost: link == "failsafe",
            reasons,
        })
    }

    pub fn reasons(&self) -> &[Reason] {
        &self.reasons
    }

    pub fn baseline(&self, movement: Movement) -> Result<(), String> {
        if movement.sensor() {
            if !self.tilt.is_some_and(|v| v.iter().all(|x| x.abs() <= 5)) {
                return Err("No level reading. Set the drone flat and still.".into());
            }
        } else if !self.good
            || !self.arm_off
            || !self.sticks.is_some_and(|v| v.iter().all(|x| x.abs() <= 10))
        {
            return Err(
                "Need a good radio link, arm off, sticks centered and throttle low.".into(),
            );
        }
        Ok(())
    }

    pub fn check(&self, movement: Movement, now: Self) -> Result<(), String> {
        if self.drone != now.drone {
            return Err("Board changed.".into());
        }
        if movement == Lost {
            return if now.lost {
                Ok(())
            } else if now.good {
                Err("Failsafe not seen: the receiver still sends stick values, so the board cannot see the loss. Set the failsafe of the transmitter and receiver.".into())
            } else {
                Err("Failsafe not seen. Check the receiver settings.".into())
            };
        }
        if movement.sensor() {
            let axis = usize::from(movement == NoseDown);
            return compare(self.tilt, now.tilt, &["roll", "pitch"], axis, 10);
        }
        if !now.good || !now.arm_off {
            return Err("Check radio link and keep arm off.".into());
        }
        let axis = match movement {
            Roll => 0,
            Pitch => 1,
            Yaw => 2,
            Throttle => 3,
            _ => unreachable!(),
        };
        compare(
            self.sticks,
            now.sticks,
            &["roll", "pitch", "yaw", "throttle"],
            axis,
            20,
        )
    }
}

fn compare<const N: usize>(
    start: Option<[i16; N]>,
    end: Option<[i16; N]>,
    names: &[&str; N],
    axis: usize,
    min: i16,
) -> Result<(), String> {
    let (Some(a), Some(b)) = (start, end) else {
        return Err("Missing live values.".into());
    };
    let name = names[axis];
    let delta = b[axis] - a[axis];
    for i in 0..N {
        if i != axis && (b[i] - a[i]).abs() >= min {
            return Err(if delta.abs() < min {
                format!("{} moved instead of {name}. Check the mapping.", names[i])
            } else {
                format!("{} also moved. Try one control at a time.", names[i])
            });
        }
    }
    if delta <= -min {
        return Err(format!("{name} moved in the opposite direction."));
    }
    if delta < min || b[axis] <= 0 {
        return Err(format!("{name} moved too little to verify."));
    }
    Ok(())
}
