/**
 * Re-exports canonical line-segment batching and solid-mesh utilities from
 * `../vector-engine` for Apollo renderer scenes and geometry builders.
 */

export {
  LINE_INSTANCE_STRIDE_BYTES,
  LINE_INSTANCE_STRIDE_FLOATS,
  LineSegmentBatch,
  SILHOUETTE_INSTANCE_STRIDE_BYTES,
  SILHOUETTE_INSTANCE_STRIDE_FLOATS,
  SolidMeshBuilder,
  computeSolidMeshNormals,
  extractSilhouetteEdges,
  type SolidMeshData,
} from "../vector-engine";
