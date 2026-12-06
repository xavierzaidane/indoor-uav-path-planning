import {
  BoxGeometry,
  BufferGeometry,
  EdgesGeometry,
  Group,
  LineBasicMaterial,
  LineSegments,
  Mesh,
  MeshStandardMaterial,
  Vector3,
} from 'three'
import type { Obstacle3D } from '../../types/drone'

export type VisualObstacleKind =
  | 'table'
  | 'cabinet'
  | 'rack'
  | 'wall'
  | 'zone'
  | 'sofa'
  | 'bed'
  | 'fridge'

export function classifyObstacleVisual(obs: Obstacle3D): VisualObstacleKind {
  const token = `${obs.id} ${obs.name}`.toLowerCase()
  if (obs.kind === 'wall') return 'wall'
  if (obs.kind === 'rack' || /rack|shelf/.test(token)) return 'rack'
  if (/sofa|couch/.test(token)) return 'sofa'
  if (/\bbed\b/.test(token)) return 'bed'
  if (/fridge|refrigerator/.test(token)) return 'fridge'
  if (obs.kind === 'furniture') {
    if (/table|desk/.test(token) || obs.size.y <= 1.1) return 'table'
    return 'cabinet'
  }
  if (/table|desk/.test(token)) return 'table'
  if (/cabinet|wardrobe|closet/.test(token)) return 'cabinet'
  if (obs.kind === 'zone' || obs.kind === 'pillar') return 'zone'
  return 'wall'
}

function enableShadows(group: Group, cast = true, receive = true) {
  group.traverse((obj) => {
    if (obj instanceof Mesh) {
      obj.castShadow = cast
      obj.receiveShadow = receive
    }
  })
}

function addCrispEdges(mesh: Mesh, color: number, opacity = 0.45) {
  const edges = new LineSegments(
    new EdgesGeometry(mesh.geometry),
    new LineBasicMaterial({ color, transparent: true, opacity }),
  )
  edges.position.copy(mesh.position)
  edges.rotation.copy(mesh.rotation)
  return edges
}

/**
 * Builds the floating architectural diorama floor slab (0.25m thick, #262B33),
 * clipped 1m tile grid (opacity 0.15), and 0.4m cutaway perimeter walls.
 * Purely visual: perimeter walls sit outside [-widthX/2, +widthX/2] x [-depthZ/2, +depthZ/2].
 */
export function buildDioramaBase(widthX: number, depthZ: number, floorColor = 0x262b33): Group {
  const group = new Group()
  group.name = 'diorama-base'

  const wallThick = 0.14
  const wallHeight = 0.4
  const slabThickness = 0.25
  const outerW = widthX + wallThick * 2
  const outerD = depthZ + wallThick * 2

  // 1. Thick architectural floor slab (default #262B33, warmer #323741 for family_house)
  const slabMat = new MeshStandardMaterial({
    color: floorColor,
    roughness: 0.88,
    metalness: 0.06,
  })
  const slab = new Mesh(new BoxGeometry(outerW, slabThickness, outerD), slabMat)
  slab.position.set(0, -slabThickness / 2, 0)
  slab.receiveShadow = true
  slab.castShadow = false
  group.add(slab)
  group.add(addCrispEdges(slab, 0x3b4452, 0.4))

  // Subtle dark plinth under-edge to accentuate floating scale-model depth
  const trimMat = new MeshStandardMaterial({
    color: 0x15191f,
    roughness: 0.92,
    metalness: 0.1,
  })
  const lowerTrim = new Mesh(new BoxGeometry(outerW - 0.04, 0.04, outerD - 0.04), trimMat)
  lowerTrim.position.set(0, -slabThickness + 0.02, 0)
  group.add(lowerTrim)

  // 2. Clipped 1-meter interior floor tile grid (opacity 0.15)
  const hw = widthX / 2
  const hd = depthZ / 2
  const gridPoints: Vector3[] = []
  const yGrid = 0.004

  for (let x = Math.ceil(-hw); x <= Math.floor(hw); x += 1) {
    gridPoints.push(new Vector3(x, yGrid, -hd), new Vector3(x, yGrid, hd))
  }
  for (let z = Math.ceil(-hd); z <= Math.floor(hd); z += 1) {
    gridPoints.push(new Vector3(-hw, yGrid, z), new Vector3(hw, yGrid, z))
  }
  // Room boundary hairline
  gridPoints.push(
    new Vector3(-hw, yGrid, -hd), new Vector3(hw, yGrid, -hd),
    new Vector3(hw, yGrid, -hd), new Vector3(hw, yGrid, hd),
    new Vector3(hw, yGrid, hd), new Vector3(-hw, yGrid, hd),
    new Vector3(-hw, yGrid, hd), new Vector3(-hw, yGrid, -hd),
  )

  const gridGeo = new BufferGeometry().setFromPoints(gridPoints)
  const gridLines = new LineSegments(
    gridGeo,
    new LineBasicMaterial({ color: 0xb0becf, transparent: true, opacity: 0.15 }),
  )
  group.add(gridLines)

  // 3. Low cutaway perimeter walls (0.4m high) around outer slab edge
  const perimeterMat = new MeshStandardMaterial({
    color: 0x333b46,
    roughness: 0.82,
    metalness: 0.08,
  })
  const wallSpecs: Array<{ w: number; d: number; x: number; z: number }> = [
    { w: outerW, d: wallThick, x: 0, z: -(hd + wallThick / 2) },
    { w: outerW, d: wallThick, x: 0, z: hd + wallThick / 2 },
    { w: wallThick, d: depthZ, x: -(hw + wallThick / 2), z: 0 },
    { w: wallThick, d: depthZ, x: hw + wallThick / 2, z: 0 },
  ]

  for (const spec of wallSpecs) {
    const wall = new Mesh(new BoxGeometry(spec.w, wallHeight, spec.d), perimeterMat)
    wall.position.set(spec.x, wallHeight / 2, spec.z)
    wall.castShadow = true
    wall.receiveShadow = true
    group.add(wall)
    group.add(addCrispEdges(wall, 0x525e6f, 0.45))
  }

  return group
}

function createProceduralTable(w: number, h: number, d: number, isWarning: boolean): Group {
  const group = new Group()
  const topThick = Math.min(0.06, h * 0.25)
  const legHeight = Math.max(0.05, h - topThick)
  const legSize = Math.min(0.07, Math.min(w, d) * 0.12)

  // Matte architectural oak/walnut tabletop
  const topMat = new MeshStandardMaterial({
    color: isWarning ? 0x8f6b3e : 0x7b5e46,
    roughness: 0.72,
    metalness: 0.06,
  })
  const top = new Mesh(new BoxGeometry(w, topThick, d), topMat)
  top.position.set(0, h - topThick / 2, 0)
  group.add(top)
  group.add(addCrispEdges(top, 0xa88a6d, 0.3))

  // Recessed dark structural apron beneath tabletop
  const frameMat = new MeshStandardMaterial({
    color: 0x20252d,
    roughness: 0.65,
    metalness: 0.25,
  })
  const apronH = Math.min(0.05, legHeight * 0.2)
  const apron = new Mesh(
    new BoxGeometry(Math.max(0.05, w - legSize * 2), apronH, Math.max(0.05, d - legSize * 2)),
    frameMat,
  )
  apron.position.set(0, h - topThick - apronH / 2, 0)
  group.add(apron)

  // 4 corner legs strictly inside bounding box
  const legGeo = new BoxGeometry(legSize, legHeight, legSize)
  const ox = Math.max(0, w / 2 - legSize * 0.85)
  const oz = Math.max(0, d / 2 - legSize * 0.85)
  for (const [sx, sz] of [[-1, -1], [1, -1], [-1, 1], [1, 1]]) {
    const leg = new Mesh(legGeo, frameMat)
    leg.position.set(sx * ox, legHeight / 2, sz * oz)
    group.add(leg)
  }

  enableShadows(group, true, true)
  return group
}

function createProceduralCabinet(w: number, h: number, d: number, isWarning: boolean): Group {
  const group = new Group()
  const plinthH = Math.min(0.08, h * 0.1)
  const bodyH = Math.max(0.1, h - plinthH)

  const plinthMat = new MeshStandardMaterial({
    color: 0x1b2027,
    roughness: 0.85,
    metalness: 0.12,
  })
  const plinth = new Mesh(
    new BoxGeometry(Math.max(0.05, w - 0.04), plinthH, Math.max(0.05, d - 0.04)),
    plinthMat,
  )
  plinth.position.set(0, plinthH / 2, 0)
  group.add(plinth)

  const bodyMat = new MeshStandardMaterial({
    color: isWarning ? 0x5c4a35 : 0x3b4452,
    roughness: 0.74,
    metalness: 0.1,
  })
  const body = new Mesh(new BoxGeometry(w, bodyH, d), bodyMat)
  body.position.set(0, plinthH + bodyH / 2, 0)
  group.add(body)
  group.add(addCrispEdges(body, 0x5d6b7f, 0.42))

  // Door seam + dual vertical panel accents & handles on both wide faces
  const seamMat = new MeshStandardMaterial({ color: 0x171b21, roughness: 0.9, metalness: 0.05 })
  const handleMat = new MeshStandardMaterial({ color: 0x94a3b8, roughness: 0.35, metalness: 0.65 })
  const wideAlongX = w >= d
  const doorHeight = bodyH - 0.12
  const handleH = Math.min(0.28, doorHeight * 0.25)

  for (const side of [-1, 1]) {
    if (wideAlongX) {
      const zFace = side * (d / 2 - 0.004)
      const seam = new Mesh(new BoxGeometry(0.014, doorHeight, 0.012), seamMat)
      seam.position.set(0, plinthH + bodyH / 2, zFace)
      group.add(seam)

      for (const hSide of [-1, 1]) {
        const handle = new Mesh(new BoxGeometry(0.018, handleH, 0.016), handleMat)
        handle.position.set(hSide * Math.min(0.08, w * 0.12), plinthH + bodyH * 0.52, zFace)
        group.add(handle)
      }
    } else {
      const xFace = side * (w / 2 - 0.004)
      const seam = new Mesh(new BoxGeometry(0.012, doorHeight, 0.014), seamMat)
      seam.position.set(xFace, plinthH + bodyH / 2, 0)
      group.add(seam)

      for (const hSide of [-1, 1]) {
        const handle = new Mesh(new BoxGeometry(0.016, handleH, 0.018), handleMat)
        handle.position.set(xFace, plinthH + bodyH * 0.52, hSide * Math.min(0.08, d * 0.12))
        group.add(handle)
      }
    }
  }

  enableShadows(group, true, true)
  return group
}

function createProceduralRack(w: number, h: number, d: number, isWarning: boolean, seedText: string): Group {
  const group = new Group()
  const postSize = Math.min(0.08, Math.min(w, d) * 0.12)
  const shelfThick = 0.055

  const postMat = new MeshStandardMaterial({
    color: isWarning ? 0x8f6b3e : 0x4b5769,
    roughness: 0.55,
    metalness: 0.38,
  })
  const shelfMat = new MeshStandardMaterial({
    color: 0x2b323d,
    roughness: 0.78,
    metalness: 0.16,
  })
  const cargoPalette = [0xb38452, 0x8d6741, 0x5c6f84, 0x465466]

  // Determine upright bays along the longer horizontal axis
  const longAlongX = w >= d
  const longSpan = longAlongX ? w : d
  const bayCount = Math.max(1, Math.round(longSpan / 3.0))
  const postGeo = new BoxGeometry(postSize, h, postSize)

  for (let b = 0; b <= bayCount; b++) {
    const t = b / bayCount
    const longCoord = -longSpan / 2 + postSize / 2 + t * (longSpan - postSize)
    for (const side of [-1, 1]) {
      const shortCoord = side * ((longAlongX ? d : w) / 2 - postSize / 2)
      const post = new Mesh(postGeo, postMat)
      post.position.set(
        longAlongX ? longCoord : shortCoord,
        h / 2,
        longAlongX ? shortCoord : longCoord,
      )
      group.add(post)
    }
  }

  // Horizontal shelf decks (3 to 4 tiers based on height)
  const tiers = Math.max(2, Math.min(4, Math.round(h / 1.15)))
  const topY = h - shelfThick / 2
  const bottomY = Math.min(0.28, h * 0.14)
  const shelfW = Math.max(0.08, w - postSize * 0.3)
  const shelfD = Math.max(0.08, d - postSize * 0.3)
  const shelfGeo = new BoxGeometry(shelfW, shelfThick, shelfD)

  // Deterministic hash for cargo placement
  let hash = 0
  for (let i = 0; i < seedText.length; i++) {
    hash = (hash * 31 + seedText.charCodeAt(i)) >>> 0
  }
  const nextRand = () => {
    hash = (hash * 1664525 + 1013904223) >>> 0
    return (hash & 0xffff) / 0xffff
  }

  const tierYs: number[] = []
  for (let t = 0; t < tiers; t++) {
    const frac = tiers === 1 ? 1 : t / (tiers - 1)
    const y = bottomY + frac * (topY - bottomY)
    tierYs.push(y)
    const shelf = new Mesh(shelfGeo, shelfMat)
    shelf.position.set(0, y, 0)
    group.add(shelf)
  }

  // Place deterministic cargo boxes neatly on intermediate shelf decks
  const clearance = tiers > 1 ? (tierYs[1] - tierYs[0]) - shelfThick : h * 0.5
  const shortSpan = longAlongX ? d : w
  const boxDepth = Math.min(shortSpan * 0.72, 0.78)
  const usableLong = Math.max(0.2, longSpan - postSize * 2.5)
  const slotsPerShelf = Math.max(1, Math.min(8, Math.floor(usableLong / 1.15)))

  for (let t = 0; t < tierYs.length - 1; t++) {
    const deckTop = tierYs[t] + shelfThick / 2
    const maxBoxH = Math.max(0.12, Math.min(0.68, clearance * 0.72))
    for (let s = 0; s < slotsPerShelf; s++) {
      if (nextRand() < 0.28) continue // leave realistic empty bays
      const boxLong = Math.min((usableLong / slotsPerShelf) * (0.58 + nextRand() * 0.25), 0.95)
      const boxH = maxBoxH * (0.55 + nextRand() * 0.42)
      const boxShort = boxDepth * (0.72 + nextRand() * 0.24)
      const slotCenter = -usableLong / 2 + ((s + 0.5) / slotsPerShelf) * usableLong
      const jitter = (nextRand() - 0.5) * Math.max(0, (usableLong / slotsPerShelf - boxLong) * 0.35)
      const colorHex = cargoPalette[Math.floor(nextRand() * cargoPalette.length)]

      const cargo = new Mesh(
        new BoxGeometry(longAlongX ? boxLong : boxShort, boxH, longAlongX ? boxShort : boxLong),
        new MeshStandardMaterial({ color: colorHex, roughness: 0.8, metalness: 0.05 }),
      )
      cargo.position.set(
        longAlongX ? slotCenter + jitter : 0,
        deckTop + boxH / 2,
        longAlongX ? 0 : slotCenter + jitter,
      )
      group.add(cargo)
    }
  }

  enableShadows(group, true, true)
  return group
}

function createProceduralWall(w: number, h: number, d: number, isWarning: boolean): Group {
  const group = new Group()

  const wallMat = new MeshStandardMaterial({
    color: isWarning ? 0x4b3a30 : 0x333b46,
    roughness: 0.84,
    metalness: 0.06,
  })
  const wall = new Mesh(new BoxGeometry(w, h, d), wallMat)
  wall.position.set(0, h / 2, 0)
  group.add(wall)
  group.add(addCrispEdges(wall, isWarning ? 0xd97706 : 0x596678, isWarning ? 0.65 : 0.48))

  // Dark architectural baseboard at the bottom (0.10m tall)
  const baseH = Math.min(0.1, h * 0.15)
  const baseMat = new MeshStandardMaterial({
    color: 0x171b21,
    roughness: 0.9,
    metalness: 0.1,
  })
  const baseboard = new Mesh(new BoxGeometry(w + 0.016, baseH, d + 0.016), baseMat)
  baseboard.position.set(0, baseH / 2, 0)
  group.add(baseboard)

  enableShadows(group, true, true)
  return group
}

function createProceduralZone(w: number, h: number, d: number, isWarning: boolean): Group {
  const group = new Group()
  const mat = new MeshStandardMaterial({
    color: isWarning ? 0x3e282d : 0x2e3640,
    roughness: 0.78,
    metalness: 0.12,
  })
  const body = new Mesh(new BoxGeometry(w, h, d), mat)
  body.position.set(0, h / 2, 0)
  group.add(body)
  group.add(addCrispEdges(body, isWarning ? 0xff5a5f : 0x64748b, 0.72))

  // Subtle top cap rim
  const capH = Math.min(0.05, h * 0.1)
  const cap = new Mesh(
    new BoxGeometry(w, capH, d),
    new MeshStandardMaterial({
      color: isWarning ? 0xff5a5f : 0x475569,
      roughness: 0.5,
      metalness: 0.2,
    }),
  )
  cap.position.set(0, h - capH / 2, 0)
  group.add(cap)

  enableShadows(group, true, true)
  return group
}

/**
 * Procedural Sofa: cushioned seat base + low backrest + armrests, strictly within (w, h, d).
 */
function createProceduralSofa(w: number, h: number, d: number, isWarning: boolean): Group {
  const group = new Group()
  const fabricMat = new MeshStandardMaterial({
    color: isWarning ? 0xa3434a : 0x5c6f82,
    roughness: 0.88,
    metalness: 0.04,
  })
  const cushionMat = new MeshStandardMaterial({
    color: isWarning ? 0xb5545b : 0x718599,
    roughness: 0.9,
    metalness: 0.02,
  })
  const legMat = new MeshStandardMaterial({
    color: 0x2a241f,
    roughness: 0.78,
    metalness: 0.1,
  })

  const legH = Math.min(0.08, h * 0.12)
  const baseH = h * 0.34
  const cushionH = h * 0.18
  const seatTopY = legH + baseH + cushionH
  const armH = Math.min(h * 0.72, seatTopY + h * 0.18)

  // Recessed base plinth
  const base = new Mesh(new BoxGeometry(w * 0.96, baseH, d * 0.96), fabricMat)
  base.position.set(0, legH + baseH / 2, 0)
  group.add(base)

  // Corner legs
  const legSize = Math.min(0.06, w * 0.08, d * 0.08)
  const lx = w / 2 - legSize * 1.2
  const lz = d / 2 - legSize * 1.2
  for (const sx of [-1, 1]) {
    for (const sz of [-1, 1]) {
      const leg = new Mesh(new BoxGeometry(legSize, legH, legSize), legMat)
      leg.position.set(sx * lx, legH / 2, sz * lz)
      group.add(leg)
    }
  }

  if (w >= d) {
    const backT = Math.min(0.2, d * 0.24)
    const armT = Math.min(0.16, w * 0.09)
    const innerW = Math.max(0.1, w - armT * 2 - 0.02)
    const seatD = Math.max(0.1, d - backT - 0.02)

    // Backrest along -Z edge
    const back = new Mesh(new BoxGeometry(w, h - legH, backT), fabricMat)
    back.position.set(0, legH + (h - legH) / 2, -d / 2 + backT / 2)
    group.add(back)
    group.add(addCrispEdges(back, 0x94a8bd, 0.25))

    // Two armrests along ±X
    for (const sx of [-1, 1]) {
      const arm = new Mesh(new BoxGeometry(armT, armH - legH, d - backT), fabricMat)
      arm.position.set(sx * (w / 2 - armT / 2), legH + (armH - legH) / 2, backT / 2)
      group.add(arm)
    }

    // Seat cushions (3 segments)
    const segCount = w >= 1.8 ? 3 : 2
    const segW = innerW / segCount - 0.02
    for (let i = 0; i < segCount; i++) {
      const cx = -innerW / 2 + (i + 0.5) * (innerW / segCount)
      const cush = new Mesh(new BoxGeometry(segW, cushionH, seatD), cushionMat)
      cush.position.set(cx, legH + baseH + cushionH / 2, backT / 2)
      group.add(cush)
    }
  } else {
    const backT = Math.min(0.2, w * 0.24)
    const armT = Math.min(0.16, d * 0.09)
    const innerD = Math.max(0.1, d - armT * 2 - 0.02)
    const seatW = Math.max(0.1, w - backT - 0.02)

    const back = new Mesh(new BoxGeometry(backT, h - legH, d), fabricMat)
    back.position.set(-w / 2 + backT / 2, legH + (h - legH) / 2, 0)
    group.add(back)
    group.add(addCrispEdges(back, 0x94a8bd, 0.25))

    for (const sz of [-1, 1]) {
      const arm = new Mesh(new BoxGeometry(w - backT, armH - legH, armT), fabricMat)
      arm.position.set(backT / 2, legH + (armH - legH) / 2, sz * (d / 2 - armT / 2))
      group.add(arm)
    }

    const cush = new Mesh(new BoxGeometry(seatW, cushionH, innerD), cushionMat)
    cush.position.set(backT / 2, legH + baseH + cushionH / 2, 0)
    group.add(cush)
  }

  enableShadows(group, true, true)
  return group
}

/**
 * Procedural Bed: wooden frame + mattress + headboard + pillows, strictly within (w, h, d).
 */
function createProceduralBed(w: number, h: number, d: number, isWarning: boolean): Group {
  const group = new Group()
  const frameMat = new MeshStandardMaterial({
    color: isWarning ? 0x943c42 : 0x6b4f3a,
    roughness: 0.72,
    metalness: 0.06,
  })
  const mattressMat = new MeshStandardMaterial({
    color: 0xd9dee6,
    roughness: 0.9,
    metalness: 0.02,
  })
  const blanketMat = new MeshStandardMaterial({
    color: isWarning ? 0xb5545b : 0x4e647a,
    roughness: 0.88,
    metalness: 0.03,
  })
  const pillowMat = new MeshStandardMaterial({
    color: 0xeef2f7,
    roughness: 0.92,
    metalness: 0.0,
  })

  const frameH = h * 0.35
  const mattressH = h * 0.35
  const pillowH = Math.min(h * 0.22, h - frameH - mattressH)
  const headT = Math.min(0.12, d * 0.08)

  // Bed frame
  const frame = new Mesh(new BoxGeometry(w, frameH, d), frameMat)
  frame.position.set(0, frameH / 2, 0)
  group.add(frame)
  group.add(addCrispEdges(frame, 0x8a6950, 0.28))

  // Headboard at +Z edge up to full height h
  const headboard = new Mesh(new BoxGeometry(w, h, headT), frameMat)
  headboard.position.set(0, h / 2, d / 2 - headT / 2)
  group.add(headboard)

  // Mattress
  const matW = w * 0.94
  const matD = Math.max(0.2, d - headT - 0.06)
  const mattress = new Mesh(new BoxGeometry(matW, mattressH, matD), mattressMat)
  mattress.position.set(0, frameH + mattressH / 2, -headT / 2)
  group.add(mattress)

  // Folded blanket covering lower 60% of mattress
  const blanketD = matD * 0.58
  const blanket = new Mesh(new BoxGeometry(matW * 1.01, 0.04, blanketD), blanketMat)
  blanket.position.set(0, frameH + mattressH + 0.01, -headT / 2 - (matD - blanketD) / 2)
  group.add(blanket)

  // Two pillows near headboard
  const pillowW = matW * 0.38
  const pillowD = Math.min(0.42, matD * 0.22)
  const pillowY = frameH + mattressH + pillowH / 2
  const pillowZ = d / 2 - headT - pillowD / 2 - 0.08
  for (const sx of [-1, 1]) {
    const pillow = new Mesh(new BoxGeometry(pillowW, pillowH, pillowD), pillowMat)
    pillow.position.set(sx * (matW * 0.24), pillowY, pillowZ)
    group.add(pillow)
  }

  enableShadows(group, true, true)
  return group
}

/**
 * Procedural Refrigerator: matte silver-white body + freezer/fridge door seam + vertical handles,
 * strictly within (w, h, d).
 */
function createProceduralFridge(w: number, h: number, d: number, isWarning: boolean): Group {
  const group = new Group()
  const bodyMat = new MeshStandardMaterial({
    color: isWarning ? 0xc97b7f : 0xd8dde4,
    roughness: 0.52,
    metalness: 0.32,
  })
  const seamMat = new MeshStandardMaterial({
    color: 0x2b313a,
    roughness: 0.8,
    metalness: 0.2,
  })
  const handleMat = new MeshStandardMaterial({
    color: 0x8b95a3,
    roughness: 0.32,
    metalness: 0.65,
  })

  const bodyW = w * 0.96
  const bodyD = d * 0.94
  const body = new Mesh(new BoxGeometry(bodyW, h, bodyD), bodyMat)
  body.position.set(0, h / 2, 0)
  group.add(body)
  group.add(addCrispEdges(body, 0x9aa4b2, 0.35))

  // Horizontal freezer/fridge split seam at 68% height on the front face (-X facing room interior)
  const seamH = 0.018
  const seam = new Mesh(new BoxGeometry(bodyW + 0.01, seamH, bodyD + 0.01), seamMat)
  seam.position.set(0, h * 0.68, 0)
  group.add(seam)

  // Subtle vertical door handles along -X front face (kept strictly within [-w/2, +w/2])
  const handleThick = Math.min(0.02, (w - bodyW) / 2)
  const handleX = -bodyW / 2 - handleThick / 2
  const handleZ = bodyD * 0.32
  const upperHandle = new Mesh(new BoxGeometry(handleThick, h * 0.18, 0.025), handleMat)
  upperHandle.position.set(handleX, h * 0.82, handleZ)
  group.add(upperHandle)

  const lowerHandle = new Mesh(new BoxGeometry(handleThick, h * 0.28, 0.025), handleMat)
  lowerHandle.position.set(handleX, h * 0.48, handleZ)
  group.add(lowerHandle)

  enableShadows(group, true, true)
  return group
}

/**
 * Creates a semantic procedural 3D obstacle strictly honoring obs.size (x, y, z)
 * with base centered at local (0, 0, 0) and top at y = obs.size.y.
 */
export function createSemanticObstacle(obs: Obstacle3D): Group {
  const visualKind = classifyObstacleVisual(obs)
  const { x: w, y: h, z: d } = obs.size
  const isWarning = obs.status === 'warning'

  let meshGroup: Group
  switch (visualKind) {
    case 'table':
      meshGroup = createProceduralTable(w, h, d, isWarning)
      break
    case 'cabinet':
      meshGroup = createProceduralCabinet(w, h, d, isWarning)
      break
    case 'rack':
      meshGroup = createProceduralRack(w, h, d, isWarning, obs.id)
      break
    case 'sofa':
      meshGroup = createProceduralSofa(w, h, d, isWarning)
      break
    case 'bed':
      meshGroup = createProceduralBed(w, h, d, isWarning)
      break
    case 'fridge':
      meshGroup = createProceduralFridge(w, h, d, isWarning)
      break
    case 'zone':
      meshGroup = createProceduralZone(w, h, d, isWarning)
      break
    case 'wall':
    default:
      meshGroup = createProceduralWall(w, h, d, isWarning)
      break
  }

  meshGroup.userData.assetId = obs.id
  meshGroup.userData.assetName = obs.name
  meshGroup.userData.visualKind = visualKind
  return meshGroup
}

/**
 * Builds translucent Minkowski inflation shells (expanded by uavRadius) around all obstacles
 * for the Right Toolbar "Toggle Safety Inflation Zone" visualization.
 */
export function buildSafetyZoneGroup(obstacles: Obstacle3D[], uavRadius: number): Group {
  const group = new Group()
  group.name = 'safety-inflation-zones'
  const r = Math.max(0.05, uavRadius)

  for (const obs of obstacles) {
    const shellW = obs.size.x + r * 2
    const shellH = obs.size.y + r
    const shellD = obs.size.z + r * 2
    const shellGroup = new Group()

    const geo = new BoxGeometry(shellW, shellH, shellD)
    const mat = new MeshStandardMaterial({
      color: obs.status === 'warning' ? 0xff5a5f : 0xd4ff33,
      transparent: true,
      opacity: 0.08,
      roughness: 0.9,
      metalness: 0.0,
      depthWrite: false,
    })
    const mesh = new Mesh(geo, mat)
    mesh.position.set(0, shellH / 2, 0)
    shellGroup.add(mesh)

    const wire = new LineSegments(
      new EdgesGeometry(geo),
      new LineBasicMaterial({
        color: obs.status === 'warning' ? 0xff6b6b : 0xd4ff33,
        transparent: true,
        opacity: 0.34,
      }),
    )
    wire.position.set(0, shellH / 2, 0)
    shellGroup.add(wire)

    shellGroup.position.set(obs.position.x, obs.position.y, obs.position.z)
    group.add(shellGroup)
  }

  return group
}
