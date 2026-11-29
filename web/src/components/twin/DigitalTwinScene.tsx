import ThreeTwinLayer, { type TwinLayers } from './ThreeTwinLayer'
import type { CameraPreset } from './twinData'

interface Props {
  selectedId: string
  onSelectAsset: (id: string) => void
  layers: TwinLayers
  running: boolean
  cameraCommand: { preset: CameraPreset; revision: number }
  focusRevision: number
}

export default function DigitalTwinScene({
  selectedId,
  layers,
  running,
  cameraCommand,
  focusRevision,
}: Props) {
  return (
    <div className="twin-scene" data-testid="digital-twin-scene">
      <ThreeTwinLayer
        selectedId={selectedId}
        layers={layers}
        running={running}
        cameraCommand={cameraCommand}
        focusRevision={focusRevision}
      />
      <div className="twin-scene__engine-badge" aria-label="渲染引擎">
        <span>THREE.JS</span><i /> <span>CARTESIAN 20×20M</span>
      </div>
    </div>
  )
}
