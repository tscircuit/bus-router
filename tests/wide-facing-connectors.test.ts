import { expect, test } from "bun:test"
import { BusRoutePipeline } from "lib/BusRoutePipeline"
import {
  type BusRouterInput,
  IdentifyBusTerminalObstaclesSolver,
} from "lib/IdentifyBusTerminalObstaclesSolver"

test("partitions wide parallel connector rows across the channel using connectionPatches regardless of pointIds order", () => {
  const wideConnectorInput: BusRouterInput = {
    traceWidth: 0.15,
    traceSpacing: 0.15,
    obstacles: [
      ...Array.from({ length: 6 }, (_, index) => ({
        type: "rect",
        center: { x: index * 5, y: 0 },
        width: 0.8,
        height: 0.8,
        connectedTo: [`a_${index}`],
      })),
      ...Array.from({ length: 6 }, (_, index) => ({
        type: "rect",
        center: { x: index * 5, y: 10 },
        width: 0.8,
        height: 0.8,
        connectedTo: [`b_${index}`],
      })),
    ],
    bus: {
      busId: "wide_bus",
      pointIds: [
        ...Array.from({ length: 6 }, (_, index) => `a_${index}`),
        ...Array.from({ length: 6 }, (_, index) => `b_${index}`),
      ],
      connectionPatches: Array.from({ length: 6 }, (_, index) => ({
        connectionId: `net_${index}`,
        pointIds:
          index % 2 === 0
            ? [`a_${index}`, `b_${index}`]
            : [`b_${index}`, `a_${index}`],
      })),
    },
  }

  const terminalSolver = new IdentifyBusTerminalObstaclesSolver(
    wideConnectorInput,
  )
  terminalSolver.solve()
  expect(terminalSolver.solved).toBe(true)

  const detection = terminalSolver.getOutput()
  expect(detection?.busStart.obstacleIndices).toEqual([0, 1, 2, 3, 4, 5])
  expect(detection?.busEnd.obstacleIndices).toEqual([6, 7, 8, 9, 10, 11])

  const pipeline = new BusRoutePipeline(wideConnectorInput)
  pipeline.solve()
  expect(pipeline.solved).toBe(true)
  expect(pipeline.getOutput()?.tracePaths).toHaveLength(6)
})
