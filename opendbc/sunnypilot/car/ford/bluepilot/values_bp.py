"""BluePilot: Ford longitudinal constants."""


class FordSafetyFlagsBP:
  """BluePilot Ford safety flags in the SP safety param. BluePilot allocates bits from 14 down, sunnypilot from 0 up.
  Bit 15 is unusable (CarParamsSP.safetyParam is an Int16). Next free bit: 13."""
  REGEN_BLEND = 1 << 14  # panda accepts propulsion requests down to REGEN_MIN_GAS


# Deepest propulsion (regen) request with REGEN_BLEND set, m/s^2. Must match ford.h (raw 340).
REGEN_MIN_GAS = -1.6

# Cars with their own deep floor, m/s^2: no Mach-E request calibration, and no pack limit needed. The panda still
# allows REGEN_MIN_GAS. Lightning: a first test value, not measured (nothing deeper than -0.5 has been requested).
FORD_REGEN_CAR_FLOOR = {'FORD_F_150_LIGHTNING_MK1': -0.8}

# Loaded mass (kg) for the regen decel the pack can absorb: charge-power limit / (mass x speed)
FORD_REGEN_MASS_KG = {
  'FORD_MUSTANG_MACH_E_MK1': 2300.,
  'FORD_MUSTANG_MACH_E_MK1_5': 2300.,
}
FORD_REGEN_MASS_DEFAULT_KG = 3000.
