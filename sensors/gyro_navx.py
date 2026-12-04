from wpimath import units, Pose2d
from commands2 import Command, cmd
from navx import Navx, NavxMessage
from .. import logger, telemetry, utils

class Gyro():
  def __init__(
      self
    ) -> None:
    self._telemetryName = "Robot/Sensors/Gyro"

    self._gyro = Navx.usb(200)
    self._gyro.enableMessages(NavxMessage.ALL)

    self._yawOffset: units.degrees = 0

    utils.addRobotPeriodic(self._periodic)

  def _periodic(self) -> None:
    self._updateTelemetry()
  
  def getHeading(self) -> units.degrees:
    return self._gyro.getYaw() or 0 + self._yawOffset
  
  def getPitch(self) -> units.degrees:
    return self._gyro.getPitch() or 0
  
  def getRoll(self) -> units.degrees:
    return self._gyro.getRoll() or 0

  def getAngularVelocity(self) -> units.degrees_per_second:
    return units.radians_to_degrees(self._gyro.getAngularVelocity().__getattribute__("z") or 0)

  def _reset(self, heading: units.degrees = 0) -> None:
    self._yawOffset = -heading if heading != 0 else 0
    self._gyro.resetYaw()

  def resetRobotToField(self, robotPose: Pose2d) -> None:
    self._reset(utils.wrapAngle(robotPose.rotation().degrees() + utils.getValueForAlliance(0.0, 180.0)))

  def reset(self) -> Command:
    return cmd.run_once(self._reset).with_name("Gyro:Reset")
  
  def isConnected(self) -> bool:
    return self._gyro.isConnected()
  
  def _updateTelemetry(self) -> None:
    telemetry.log(f'{self._telemetryName}/IsConnected', self.isConnected())
    telemetry.log(f'{self._telemetryName}/Heading', self.getHeading())
    telemetry.log(f'{self._telemetryName}/Pitch', self.getPitch())
    telemetry.log(f'{self._telemetryName}/Roll', self.getRoll())
    telemetry.log(f'{self._telemetryName}/AngularVelocity', self.getAngularVelocity())
