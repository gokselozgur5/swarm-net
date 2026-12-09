use swarm_core::{
    decode_strobe_pulses, OpticalBand, OpticalBeaconError, StrobeConfig, StrobePulse,
};

#[test]
fn oversized_non_first_pulse_is_rejected_not_panicking() {
    let pulses = [
        StrobePulse {
            duration_ms: 10.0,
            is_lit: true,
            intensity: 1.0,
        },
        StrobePulse {
            duration_ms: 1e300,
            is_lit: false,
            intensity: 0.0,
        },
    ];
    let out = std::panic::catch_unwind(|| {
        decode_strobe_pulses(
            &pulses,
            OpticalBand::Infrared850nm,
            &StrobeConfig::default(),
        )
    });
    assert_eq!(
        out.ok(),
        Some(Err(OpticalBeaconError::InvalidStrobeSequence))
    );
}

#[test]
fn oversized_first_pulse_is_rejected() {
    let pulses = [StrobePulse {
        duration_ms: 1e300,
        is_lit: true,
        intensity: 1.0,
    }];
    let res = decode_strobe_pulses(
        &pulses,
        OpticalBand::Infrared850nm,
        &StrobeConfig::default(),
    );
    assert_eq!(res, Err(OpticalBeaconError::InvalidStrobeSequence));
}
