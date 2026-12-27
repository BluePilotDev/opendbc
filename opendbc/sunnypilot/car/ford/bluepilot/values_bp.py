"""BluePilot: Ford longitudinal constants."""


class FordSafetyFlagsBP:
  """BluePilot Ford safety flags in the SP safety param. BluePilot allocates bits from 14 down; the lateral library has
  0-12 (bluepilot_lateral core/values_ext.py FordSafetyFlagsSP). Bit 15 is unusable (CarParamsSP.safetyParam is an
  Int16). Next free bit: 13."""
  REGEN_BLEND = 1 << 14  # panda accepts propulsion requests down to REGEN_MIN_GAS


# Deepest propulsion (regen) request with REGEN_BLEND set, m/s^2. Must match ford.h (raw 340).
REGEN_MIN_GAS = -1.6

# Loaded mass (kg) for the regen decel the pack can absorb: charge-power limit / (mass x speed)
FORD_REGEN_MASS_KG = {
  'FORD_MUSTANG_MACH_E_MK1': 2300.,
  'FORD_MUSTANG_MACH_E_MK1_5': 2300.,
}
FORD_REGEN_MASS_DEFAULT_KG = 3000.
