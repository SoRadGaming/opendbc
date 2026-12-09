from dataclasses import dataclass as _dataclass, field, is_dataclass
from enum import Enum, StrEnum as _StrEnum, auto
from typing import dataclass_transform, get_origin

import os
import capnp
from opendbc.car.common.basedir import BASEDIR

capnp.remove_import_hook()
car = capnp.load(os.path.join(BASEDIR, "car.capnp"), imports=[BASEDIR])

CarState = car.CarState
RadarData = car.RadarData
CarControl = car.CarControl
CarParams = car.CarParams

CarStateT = capnp.lib.capnp._StructModule
RadarDataT = capnp.lib.capnp._StructModule
CarControlT = capnp.lib.capnp._StructModule
CarParamsT = capnp.lib.capnp._StructModule

# sunnypilot structs

AUTO_OBJ = object()


def auto_field():
  return AUTO_OBJ


@dataclass_transform()
def auto_dataclass(cls=None, /, **kwargs):
  cls_annotations = cls.__dict__.get('__annotations__', {})
  for name, typ in cls_annotations.items():
    current_value = getattr(cls, name)
    if current_value is AUTO_OBJ:
      origin_typ = get_origin(typ) or typ
      if isinstance(origin_typ, str):
        raise TypeError(f"Forward references are not supported for auto_field: '{origin_typ}'. Use a default_factory with lambda instead.")
      elif origin_typ in (int, float, str, bytes, list, tuple, bool) or is_dataclass(origin_typ):
        setattr(cls, name, field(default_factory=origin_typ))
      elif issubclass(origin_typ, Enum):  # first enum is the default
        setattr(cls, name, field(default=next(iter(origin_typ))))
      else:
        raise TypeError(f"Unsupported type for auto_field: {origin_typ}")

  # TODO: use slots, this prevents accidentally setting attributes that don't exist
  return _dataclass(cls, **kwargs)


class StrEnum(_StrEnum):
  @staticmethod
  def _generate_next_value_(name, start, count, last_values):
    # auto() defaults to name.lower()
    return name


@auto_dataclass
class CarParamsSP:
  flags: int = auto_field()        # flags for car specific quirks
  safetyParam: int = auto_field()  # flags for custom safety flags
  pcmCruiseSpeed: bool = auto_field()
  intelligentCruiseButtonManagementAvailable: bool = auto_field()
  enableGasInterceptor: bool = auto_field()

  neuralNetworkLateralControl: 'CarParamsSP.NeuralNetworkLateralControl' = field(default_factory=lambda: CarParamsSP.NeuralNetworkLateralControl())

  @auto_dataclass
  class NeuralNetworkLateralControl:
    model: 'CarParamsSP.NeuralNetworkLateralControl.Model' = field(default_factory=lambda: CarParamsSP.NeuralNetworkLateralControl.Model())
    fuzzyFingerprint: bool = auto_field()

    @auto_dataclass
    class Model:
      path: str = auto_field()
      name: str = auto_field()


@auto_dataclass
class ModularAssistiveDrivingSystem:
  state: 'ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState' = field(
    default_factory=lambda: ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState.disabled
  )
  enabled: bool = auto_field()
  active: bool = auto_field()
  available: bool = auto_field()

  class ModularAssistiveDrivingSystemState(StrEnum):
    disabled = auto()
    paused = auto()
    enabled = auto()
    softDisabling = auto()
    overriding = auto()


@auto_dataclass
class IntelligentCruiseButtonManagement:
  state: 'IntelligentCruiseButtonManagement.IntelligentCruiseButtonManagementState' = field(
    default_factory=lambda: IntelligentCruiseButtonManagement.IntelligentCruiseButtonManagementState.inactive
  )
  sendButton: 'IntelligentCruiseButtonManagement.SendButtonState' = field(
    default_factory=lambda: IntelligentCruiseButtonManagement.SendButtonState.none
  )
  vTarget: float = auto_field()

  class IntelligentCruiseButtonManagementState(StrEnum):
    inactive = auto()
    preActive = auto()
    increasing = auto()
    decreasing = auto()
    holding = auto()

  class SendButtonState(StrEnum):
    none = auto()
    increase = auto()
    decrease = auto()


@auto_dataclass
class LeadData:
  dRel: float = auto_field()
  yRel: float = auto_field()
  vRel: float = auto_field()
  aRel: float = auto_field()
  vLead: float = auto_field()
  dPath: float = auto_field()
  vLat: float = auto_field()
  vLeadK: float = auto_field()
  aLeadK: float = auto_field()
  fcw: bool = auto_field()
  status: bool = auto_field()
  aLeadTau: float = auto_field()
  modelProb: float = auto_field()
  radar: bool = auto_field()
  radarTrackId: int = auto_field()

  aLeadDEPRECATED: float = auto_field()


@auto_dataclass
class CarControlSP:
  mads: 'ModularAssistiveDrivingSystem' = field(default_factory=lambda: ModularAssistiveDrivingSystem())
  params: list['CarControlSP.Param'] = auto_field()
  leadOne: 'LeadData' = field(default_factory=lambda: LeadData())
  leadTwo: 'LeadData' = field(default_factory=lambda: LeadData())
  intelligentCruiseButtonManagement: 'IntelligentCruiseButtonManagement' = field(default_factory=lambda: IntelligentCruiseButtonManagement())
  lateralControl: 'CarControlSP.LateralControl' = field(default_factory=lambda: CarControlSP.LateralControl())
  # FORK(SPEED-LIMIT): sla-flash - the set speed the cluster flashes while Speed Limit Assist holds a press made at
  # 'now' (m/s, 0 = none): honda carcontroller.py, openpilot's own ACC_HUD only. cereal/custom.capnp
  # speedLimitNowFlash @6. Flat, so convert_carControlSP's top-level splat carries it; the name must match.
  speedLimitNowFlash: float = auto_field()

  @auto_dataclass
  class LateralControl:
    integrator: float = auto_field()
    saturated: bool = auto_field()
    integratorFrozen: bool = auto_field()
    # FORK(LKAS-GATEWAY): selfdrived's steerSaturated conditions on top of saturated (controlsd_ext.py,
    # steer_saturated.py). What 0x500 OP_SATURATED carries. cereal/custom.capnp steerSaturated @3.
    steerSaturated: bool = auto_field()

  @auto_dataclass
  class Param:
    key: str = auto_field()
    value: bytes = auto_field()
    type: 'CarControlSP.ParamType' = field(
      default_factory=lambda: CarControlSP.ParamType.string
    )

  class ParamType(StrEnum):
    string = auto()
    bool = auto()
    int = auto()
    float = auto()
    time = auto()
    json = auto()
    bytes = auto()


@auto_dataclass
class CarStateSP:
  speedLimit: float = auto_field()
  # HONDA_ELESYS: steeringTorque is latched while the EPS is under LKAS control, so no
  # consumer may read driver intent out of it. See docs/SP_GATEWAY_FIRMWARE.md.
  driverTorqueStale: bool = auto_field()
  # FORK(HONDA_ACCORD_9G_AU): the VSA's own fault, from provisional bits (opendbc/sunnypilot/car/honda/vsa_fault.py).
  # False on every other car. The names must match cereal/custom.capnp CarStateSP (card splats this dataclass into
  # custom.CarStateSP.new_message(**dict)); sunnypilot's test_vsa_fault_alert.py checks they do.
  vsaFault: bool = auto_field()
  vsaStoredFault: bool = auto_field()
  linbusGateway: 'CarStateSP.LinbusGateway' = field(default_factory=lambda: CarStateSP.LinbusGateway())
  # FORK(SPEED-LIMIT): sla-flash - the presses card took as a 'now' arm. card (sunnypilot) writes them on the capnp
  # builder after convert_to_capnp; the car layer never sets them, so here they are always zeros. cereal/custom.capnp
  # speedLimitNow @5: the same names, or the splat into custom.CarStateSP.new_message(**dict) fails.
  speedLimitNow: 'CarStateSP.SpeedLimitNow' = field(default_factory=lambda: CarStateSP.SpeedLimitNow())
  # FORK(BRAKE-LAMP-RELAY): the BLR-v1 brake-lamp board, diagnostics only (opendbc/sunnypilot/car/honda/carstate_ext.py
  # _update_blr). Same lockstep rule as above: cereal/custom.capnp CarStateSP.brakeLampRelay @6.
  brakeLampRelay: 'CarStateSP.BrakeLampRelay' = field(default_factory=lambda: CarStateSP.BrakeLampRelay())
  # FORK(HONDA_ACCORD_9G_AU) push20: the driver's VSA OFF switch, confirmed (opendbc/sunnypilot/car/honda/vsa_switch.py):
  # ESP_DISABLED rose while the SCM's VSA button was held, with no VSA fault indication. False on every other car, and
  # whenever ESP_DISABLED is set for any other reason. Same lockstep rule: cereal/custom.capnp CarStateSP.vsaOffSwitch @7.
  vsaOffSwitch: bool = auto_field()

  @auto_dataclass
  class SpeedLimitNow:
    consumedSeq: int = auto_field()
    consumedLimit: int = auto_field()
    consumedPlus: bool = auto_field()

  @auto_dataclass
  class LinbusGateway:
    engaged: bool = auto_field()
    dryRun: bool = auto_field()
    valid: bool = auto_field()
    actuating: bool = auto_field()
    present: bool = auto_field()
    # GW_STEER_GRANT (0x70B). Field names and order must stay in lockstep with
    # cereal/custom.capnp CarStateSP.LinbusGateway: card publishes this dataclass through
    # convert_to_capnp(), which splats it into custom.CarStateSP.new_message(**dict).
    grantValid: bool = auto_field()
    grantState: int = auto_field()
    grantReason: int = auto_field()
    granted: bool = auto_field()
    authority: int = auto_field()
    epsAck: bool = auto_field()
    epsLatched: bool = auto_field()
    epsErrorState: int = auto_field()
    epsFresh: bool = auto_field()
    camLkasOn: bool = auto_field()
    applied: int = auto_field()
    motorTorque: int = auto_field()
    retryIn: int = auto_field()
    latchedUntilKeyOff: bool = auto_field()
    # GW_VERSION (0x707) + GW_BUILD (0x70F). Identity, not control. Same lockstep rule as
    # the block above: names and order must match cereal/custom.capnp exactly.
    fwValid: bool = auto_field()
    fwGitHash: int = auto_field()
    fwDirty: bool = auto_field()
    fwAppSlot: bool = auto_field()
    fwBootloader: bool = auto_field()
    fwReadOnly: bool = auto_field()
    boardUid: int = auto_field()
    fwBuildValid: bool = auto_field()
    # GW_STEER_GRANT (0x70B): +1 per frame that actually arrived (grantValid also covers the
    # 500 ms after one). Same lockstep rule: cereal/custom.capnp grantSeq @27.
    grantSeq: int = auto_field()
    # GW_ACTIVE (0x704) INH_BLINKER from a fresh frame: the board's lane-change ceiling is in force. Logged
    # only. Same lockstep rule: cereal/custom.capnp blinkerCapped @28.
    blinkerCapped: bool = auto_field()

  # FORK(BRAKE-LAMP-RELAY): BLR_STATUS (0x620), BLR_ANALOG (0x621), BLR_VERSION (0x627), BLR_BUILD (0x62F). Names and
  # order must stay in lockstep with cereal/custom.capnp CarStateSP.BrakeLampRelay: card publishes this dataclass
  # through convert_to_capnp(), which splats it into custom.CarStateSP.new_message(**dict). NOTHING may read these to
  # decide anything about braking, the lamps or control: they are the board's diagnostics, for card's params and logs.
  @auto_dataclass
  class BrakeLampRelay:
    valid: bool = auto_field()
    state: int = auto_field()
    outDrive: bool = auto_field()
    wouldOn: bool = auto_field()
    request: bool = auto_field()
    cmdFresh: bool = auto_field()
    variant: int = auto_field()
    faults: int = auto_field()
    latchReason: int = auto_field()
    driverBraking: bool = auto_field()
    extSink: bool = auto_field()
    relaySnsMv: int = auto_field()
    lampSnsMv: int = auto_field()
    vbatSnsMv: int = auto_field()
    fwValid: bool = auto_field()
    fwGitHash: int = auto_field()
    fwDirty: bool = auto_field()
    bootPresent: bool = auto_field()
    bootGitLo24: int = auto_field()
    boardUid24: int = auto_field()
    optBorEn: bool = auto_field()
    buildValid: bool = auto_field()
    optDualBank: bool = auto_field()
