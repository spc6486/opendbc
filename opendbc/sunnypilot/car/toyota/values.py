"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from enum import IntFlag


class ToyotaFlagsSP(IntFlag):
  SMART_DSU = 1
  RADAR_CAN_FILTER = 2
  ZSS = 4
  STOCK_LONGITUDINAL = 8
  STOP_AND_GO_HACK = 16
  TSS2_SMOOTH = 32
  ENHANCED_BSM = 64
  # Lexus IS branch: car-branch flags use high bits so they cannot collide with flags upstream adds after 32
  TSS2_EPS = 1 << 16
  LEXUS_IS_BSM = 1 << 17  # the Lexus IS blind spot monitor polling (bsm.py); upstream ENHANCED_BSM (64) is separate
  RSA = 1 << 18       # road-sign display from the navigation speed limit (rsa.py); set on UNSUPPORTED_DSU cars
  LDA_MADS = 1 << 19  # LDA button pauses/resumes MADS, cluster LKA indicator follows MADS (mads.py); set on UNSUPPORTED_DSU cars
  GEAR_PACKET_1HZ = 1 << 20  # carstate declares GEAR_PACKET at 1 Hz instead of learning its rate; set on UNSUPPORTED_DSU cars
  ENGAGE_CANCEL_GRACE = 1 << 21  # no PCM cancel in the first frames after cruise comes on (engage_cancel.py); UNSUPPORTED_DSU


# kiBP, kiV for the PCM accel PID with TSS2_SMOOTH
TSS2_SMOOTH_KI = ([0., 3., 5., 10., 25., 36.], [0.46, 0.46, 0.31, 0.22, 0.20, 0.19])

# DBCs that define the stock 5-byte EPS_STATUS, mapped to the variant with the 8-byte EPS_STATUS a TSS2 power-steering
# ECU sends (checksum in the last byte). carstate parses with the variant when ToyotaFlagsSP.TSS2_EPS is detected.
TSS2_EPS_DBC = {
  "toyota_tnga_k_pt_generated": "toyota_tnga_k_tss2_eps_pt_generated",
}

# EPS_SCALE (STEER_TORQUE_EPS to command units, in %) for that TSS2 power-steering ECU, on the platforms where it was
# measured; others keep EPS_SCALE. interface.py writes it into the panda safety param and carstate.py scales
# steeringTorqueEps with it, so the controller and the panda use one value. On a 2017 Lexus IS the retrofit EPS reports
# about 0.80-0.81 x the command in steady hands-off steering, as the stock IS/RC EPS does; 124 converts that report to
# command units (1/0.81). Driven on routes 353-355 at 124 with no EPS fault. Keyed by platform name (CAR is a str enum).
TSS2_EPS_SCALE = {"LEXUS_IS": 124}


class ToyotaSafetyFlagsSP:
  DEFAULT = 0
  UNSUPPORTED_DSU = 1
  GAS_INTERCEPTOR = 2
  ENHANCED_BSM = 4
  LEXUS_IS_BSM = 8  # Lexus IS branch: the Lexus IS blind spot monitor polling (safety/modes/toyota.h)
  LEXUS_IS_RSA = 16  # Lexus IS branch: RSA1/RSA2 from openpilot (rsa.py); without it the panda's lists are upstream's
