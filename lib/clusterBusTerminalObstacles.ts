import type {
  BusConnectionPatch,
  BusObstacle,
  XYPoint,
} from "./IdentifyBusTerminalObstaclesSolver"

const MAX_CLUSTERING_ITERATIONS = 12

export const clusterBusTerminalObstacles = ({
  obstacles,
  candidateObstacleIndices,
  connectionPatches,
}: {
  obstacles: BusObstacle[]
  candidateObstacleIndices: number[]
  connectionPatches: BusConnectionPatch[]
}): [number[], number[]] => {
  if (candidateObstacleIndices.length <= 2) {
    const first = candidateObstacleIndices[0] ?? 0
    const second = candidateObstacleIndices[1] ?? first
    return [[first], [second]]
  }

  let seedA = candidateObstacleIndices[0] ?? 0
  let seedB = candidateObstacleIndices[1] ?? seedA
  let maxSeedDist = Number.NEGATIVE_INFINITY
  for (let i = 0; i < candidateObstacleIndices.length; i += 1) {
    const idxA = candidateObstacleIndices[i]
    if (idxA === undefined) continue
    const centerA = obstacles[idxA]?.center
    if (!centerA) continue
    for (let j = i + 1; j < candidateObstacleIndices.length; j += 1) {
      const idxB = candidateObstacleIndices[j]
      if (idxB === undefined) continue
      const centerB = obstacles[idxB]?.center
      if (!centerB) continue
      const dx = centerA.x - centerB.x
      const dy = centerA.y - centerB.y
      const distSq = dx * dx + dy * dy
      if (distSq > maxSeedDist) {
        maxSeedDist = distSq
        seedA = idxA
        seedB = idxB
      }
    }
  }

  let centroidA: XYPoint = obstacles[seedA]?.center ?? { x: 0, y: 0 }
  let centroidB: XYPoint = obstacles[seedB]?.center ?? { x: 0, y: 0 }
  let spatialA: number[] = []
  let spatialB: number[] = []
  let previousSignature = ""

  for (
    let iteration = 0;
    iteration < MAX_CLUSTERING_ITERATIONS;
    iteration += 1
  ) {
    spatialA = []
    spatialB = []
    for (const obstacleIndex of candidateObstacleIndices) {
      const center = obstacles[obstacleIndex]?.center
      if (!center) continue
      const distA =
        (center.x - centroidA.x) ** 2 + (center.y - centroidA.y) ** 2
      const distB =
        (center.x - centroidB.x) ** 2 + (center.y - centroidB.y) ** 2
      if (distA <= distB) spatialA.push(obstacleIndex)
      else spatialB.push(obstacleIndex)
    }

    if (spatialA.length === 0 || spatialB.length === 0) {
      const sorted = candidateObstacleIndices.slice().sort((idxA, idxB) => {
        const cA = obstacles[idxA]?.center ?? { x: 0, y: 0 }
        const cB = obstacles[idxB]?.center ?? { x: 0, y: 0 }
        return cA.x !== cB.x ? cA.x - cB.x : cA.y - cB.y
      })
      const mid = Math.floor(sorted.length / 2)
      spatialA = sorted.slice(0, mid).sort((a, b) => a - b)
      spatialB = sorted.slice(mid).sort((a, b) => a - b)
      break
    }

    spatialA.sort((a, b) => a - b)
    spatialB.sort((a, b) => a - b)
    const nextSignature = `${spatialA.join(",")}|${spatialB.join(",")}`

    let sumAX = 0
    let sumAY = 0
    for (const idx of spatialA) {
      sumAX += obstacles[idx]?.center.x ?? 0
      sumAY += obstacles[idx]?.center.y ?? 0
    }
    centroidA = { x: sumAX / spatialA.length, y: sumAY / spatialA.length }

    let sumBX = 0
    let sumBY = 0
    for (const idx of spatialB) {
      sumBX += obstacles[idx]?.center.x ?? 0
      sumBY += obstacles[idx]?.center.y ?? 0
    }
    centroidB = { x: sumBX / spatialB.length, y: sumBY / spatialB.length }

    if (nextSignature === previousSignature) break
    previousSignature = nextSignature
  }

  if (connectionPatches.length === 0) {
    return [spatialA, spatialB]
  }

  const inSpatialA: Record<number, boolean> = {}
  for (const idx of spatialA) inSpatialA[idx] = true

  const pointToObstacles: Record<string, number[]> = {}
  for (const obstacleIndex of candidateObstacleIndices) {
    const connectedIds = obstacles[obstacleIndex]?.connectedTo ?? []
    for (const connectedId of connectedIds) {
      const list = pointToObstacles[connectedId] ?? []
      if (!list.includes(obstacleIndex)) {
        list.push(obstacleIndex)
      }
      pointToObstacles[connectedId] = list
    }
  }

  const patchPairs: Array<{
    patchObstacles: number[]
    pairA: number
    pairB: number
  }> = []
  let allSeparatedBySpatial = true

  for (const patch of connectionPatches) {
    const patchObstacles: number[] = []
    for (const pointId of patch.pointIds) {
      const matches = pointToObstacles[pointId] ?? []
      for (const matchIdx of matches) {
        if (!patchObstacles.includes(matchIdx)) {
          patchObstacles.push(matchIdx)
        }
      }
    }
    if (patchObstacles.length < 2) continue

    let pairA = patchObstacles[0] ?? 0
    let pairB = patchObstacles[1] ?? pairA
    let bestDist = Number.NEGATIVE_INFINITY
    for (let i = 0; i < patchObstacles.length; i += 1) {
      const idxA = patchObstacles[i]
      if (idxA === undefined) continue
      const cA = obstacles[idxA]?.center
      if (!cA) continue
      for (let j = i + 1; j < patchObstacles.length; j += 1) {
        const idxB = patchObstacles[j]
        if (idxB === undefined) continue
        const cB = obstacles[idxB]?.center
        if (!cB) continue
        const distSq = (cA.x - cB.x) ** 2 + (cA.y - cB.y) ** 2
        if (distSq > bestDist) {
          bestDist = distSq
          pairA = idxA
          pairB = idxB
        }
      }
    }
    patchPairs.push({ patchObstacles, pairA, pairB })

    let hasA = false
    let hasB = false
    for (const idx of patchObstacles) {
      if (inSpatialA[idx]) hasA = true
      else hasB = true
    }
    if (!hasA || !hasB) {
      allSeparatedBySpatial = false
    }
  }

  if (allSeparatedBySpatial || patchPairs.length === 0) {
    return [spatialA, spatialB]
  }

  let axisX = 0
  let axisY = 0
  for (const entry of patchPairs) {
    const centerA = obstacles[entry.pairA]?.center
    const centerB = obstacles[entry.pairB]?.center
    if (!centerA || !centerB) continue
    const dx = centerB.x - centerA.x
    const dy = centerB.y - centerA.y
    const sign = axisX * dx + axisY * dy < 0 ? -1 : 1
    axisX += dx * sign
    axisY += dy * sign
  }

  const axisMag = Math.hypot(axisX, axisY)
  if (axisMag <= 1e-9) {
    return [spatialA, spatialB]
  }
  const unitX = axisX / axisMag
  const unitY = axisY / axisMag

  const assignedSide: Record<number, "A" | "B"> = {}
  for (const entry of patchPairs) {
    const centerA = obstacles[entry.pairA]?.center
    const centerB = obstacles[entry.pairB]?.center
    if (!centerA || !centerB) continue
    const midpointProj =
      (centerA.x + centerB.x) * 0.5 * unitX +
      (centerA.y + centerB.y) * 0.5 * unitY

    for (const obstacleIndex of entry.patchObstacles) {
      const center = obstacles[obstacleIndex]?.center
      if (!center) continue
      const proj = center.x * unitX + center.y * unitY
      assignedSide[obstacleIndex] = proj <= midpointProj ? "A" : "B"
    }
  }

  const clusterA: number[] = []
  const clusterB: number[] = []
  for (const obstacleIndex of candidateObstacleIndices) {
    if (assignedSide[obstacleIndex] === "A") clusterA.push(obstacleIndex)
    else if (assignedSide[obstacleIndex] === "B") clusterB.push(obstacleIndex)
  }

  if (clusterA.length === 0 || clusterB.length === 0) {
    return [spatialA, spatialB]
  }

  let patchSumAX = 0
  let patchSumAY = 0
  for (const idx of clusterA) {
    patchSumAX += obstacles[idx]?.center.x ?? 0
    patchSumAY += obstacles[idx]?.center.y ?? 0
  }
  const patchCentroidA = {
    x: patchSumAX / clusterA.length,
    y: patchSumAY / clusterA.length,
  }

  let patchSumBX = 0
  let patchSumBY = 0
  for (const idx of clusterB) {
    patchSumBX += obstacles[idx]?.center.x ?? 0
    patchSumBY += obstacles[idx]?.center.y ?? 0
  }
  const patchCentroidB = {
    x: patchSumBX / clusterB.length,
    y: patchSumBY / clusterB.length,
  }

  for (const obstacleIndex of candidateObstacleIndices) {
    if (assignedSide[obstacleIndex] !== undefined) continue
    const center = obstacles[obstacleIndex]?.center
    if (!center) continue
    const distA =
      (center.x - patchCentroidA.x) ** 2 + (center.y - patchCentroidA.y) ** 2
    const distB =
      (center.x - patchCentroidB.x) ** 2 + (center.y - patchCentroidB.y) ** 2
    if (distA <= distB) clusterA.push(obstacleIndex)
    else clusterB.push(obstacleIndex)
  }

  clusterA.sort((a, b) => a - b)
  clusterB.sort((a, b) => a - b)
  return [clusterA, clusterB]
}
