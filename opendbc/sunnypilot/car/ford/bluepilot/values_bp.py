"""BluePilot: Ford longitudinal constants."""


class FordSafetyFlagsBP:
  """BluePilot Ford safety flags in the SP safety param. BluePilot allocates bits from 14 down, sunnypilot from 0 up.
  Bit 15 is unusable (CarParamsSP.safetyParam is an Int16). Next free bit: 12."""
  REGEN_BLEND = 1 << 14  # panda accepts propulsion requests down to REGEN_MIN_GAS
  ONE_PEDAL_AUTO = 1 << 13  # panda accepts the 1-Pedal Drive toggle request (APIM_Data_FD1)


# Deepest propulsion (regen) request with REGEN_BLEND set, m/s^2. Must match ford.h (raw 340).
REGEN_MIN_GAS = -1.6

# Loaded mass (kg) for the regen decel the pack can absorb: charge-power limit / (mass x speed)
FORD_REGEN_MASS_KG = {
  'FORD_MUSTANG_MACH_E_MK1': 2300.,
  'FORD_MUSTANG_MACH_E_MK1_5': 2300.,
  'FORD_F_150_LIGHTNING_MK1': 3100.,
}
FORD_REGEN_MASS_DEFAULT_KG = 3000.

# Cars without the pack limit message whose regen wheel-torque limit (PrplWhlRgenMn_Tq_Actl) shrinks as the pack
# fills: wheel radius (m) turns it into the charge power the pack takes. Lightning: seen on one truck at 90-99.5%.
FORD_REGEN_TORQUE_LIMIT_WHEEL_RADIUS_M = {'FORD_F_150_LIGHTNING_MK1': 0.39}

# Cars whose 1-Pedal Drive toggle request was seen in drive logs
ONE_PEDAL_AUTO_CARS = ('FORD_MUSTANG_MACH_E_MK1', 'FORD_MUSTANG_MACH_E_MK1_5', 'FORD_F_150_LIGHTNING_MK1')
