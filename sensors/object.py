from typing import Optional
import math
from wpimath import units
from wpimath.filter import Debouncer
from wpimath.geometry import Translation2d, Rotation2d
from photonlibpy.targeting import TargetCorner
from photonlibpy.photonCamera import PhotonCamera
from .. import logger, telemetry, utils
from ..classes import ObjectSensorConfig

class ObjectSensor:
  def __init__(
      self, 
      config: ObjectSensorConfig
    ) -> None:
    self._config = config
    
    self._photonCamera = PhotonCamera(config.cameraName)
    self._photonCamera.setDriverMode(False)

    self._cameraTranslation = self._config.transform.translation().toTranslation2d()
    self._boundingBoxFactor = config.objectHeight * (config.imageWidth / (2 * math.tan(units.degreesToRadians(config.horizontalFOV / 2))))

    self._objectTranslation: Optional[Translation2d] = None    
    self._hasTarget = False

    self._hasValidObjectSensorResult: bool = False
    self._validObjectSensorResultDebouncer = Debouncer(config.validResultTimeout, Debouncer.DebounceType.kFalling)

    telemetry.log(f'{config.telemetryName}/{config.cameraName}/Stream', config.stream)

    utils.addRobotPeriodic(self._periodic)

  def _periodic(self) -> None:
    self._updateObjectTranslation()
    self._updateTelemetry()

  def _updateObjectTranslation(self) -> None:
    hasValidObjectSensorResult = False
    if self._photonCamera.isConnected():
      photonPipelineResults = self._photonCamera.getAllUnreadResults()
      if len(photonPipelineResults) > 0:
        photonPipelineResult = photonPipelineResults[-1]
        if photonPipelineResult.hasTargets():
          targets = photonPipelineResult.getTargets()
          detectedCorners = targets[0].getMinAreaRectCorners()
          boundingBoxHeight = (max(tc.y for tc in detectedCorners) - min(tc.y for tc in detectedCorners)) if len(detectedCorners) > 0 else 0
          if boundingBoxHeight != 0:
            distance = self._boundingBoxFactor / boundingBoxHeight
            self._objectTranslation = Translation2d(distance, Rotation2d.fromDegrees(-targets[0].getYaw()))
            hasValidObjectSensorResult = True
    self._hasValidObjectSensorResult = self._validObjectSensorResultDebouncer.calculate(hasValidObjectSensorResult)
    if not self._hasValidObjectSensorResult:
      self._objectTranslation = None

  def getCameraName(self) -> str:
      return self._photonCamera.getName()

  def isConnected(self) -> bool:
    return self._photonCamera.isConnected()
  
  def hasTarget(self) -> bool:
    return self._hasValidObjectSensorResult

  def getTranslation(self) -> Optional[Translation2d]:
    return self._objectTranslation + self._cameraTranslation if self._objectTranslation is not None else None

  def _updateTelemetry(self) -> None:
    telemetry.log(f'{self._config.telemetryName}/{self._config.cameraName}/IsConnected', self.isConnected())
    telemetry.log(f'{self._config.telemetryName}/{self._config.cameraName}/HasTarget', self.hasTarget())
    telemetry.log(f'{self._config.telemetryName}/{self._config.cameraName}/Translation', self.getTranslation() or Translation2d())
