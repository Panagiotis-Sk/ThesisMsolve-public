using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using MGroup.MSolve.Discretization;
using MGroup.MSolve.Discretization.Entities;

namespace MGroup.FEM.Structural.Tests.Output
{
    // Keep this enum ONLY if your project does not already define CellType in this namespace.
    public enum CellType
    {
        Shell6,
        Shell8,
        Wedge15,
        Hexa20
    }

    /// <summary>
    /// Minimal legacy ASCII VTK writer for ParaView.
    /// Writes an UNSTRUCTURED_GRID with POINTS, CELLS, CELL_TYPES and optional POINT_DATA vectors.
    /// </summary>
    public sealed class VtkFileWriter2 : IDisposable
    {
        private readonly StreamWriter writer;
        private bool meshWritten = false;
        private bool pointDataWritten = false;

        private int numPoints = 0;
        private List<INode> orderedNodes = new List<INode>();
        private Dictionary<int, int> nodeIdToVtkIndex = new Dictionary<int, int>();

        public VtkFileWriter2(string filePath, int spatialDimension, CellType unusedCellType)
        {
            // spatialDimension and unusedCellType are kept for compatibility with your existing calls.
            // This writer infers VTK cell types from element node counts.

            writer = new StreamWriter(filePath);
            writer.NewLine = "\n";

            writer.WriteLine("# vtk DataFile Version 3.0");
            writer.WriteLine("MSolve export");
            writer.WriteLine("ASCII");
            writer.WriteLine("DATASET UNSTRUCTURED_GRID");
        }

        public void WriteMesh(
            IReadOnlyDictionary<int, INode> nodesDictionary,
            IReadOnlyDictionary<int, IElementType> elementsDictionary)
        {
            if (meshWritten) throw new InvalidOperationException("WriteMesh() was already called.");

            // 1) Points (sorted by node ID, stable)
            orderedNodes = nodesDictionary.Values.OrderBy(n => n.ID).ToList();
            numPoints = orderedNodes.Count;

            nodeIdToVtkIndex = new Dictionary<int, int>(numPoints);
            for (int i = 0; i < numPoints; ++i) nodeIdToVtkIndex[orderedNodes[i].ID] = i;

            writer.WriteLine($"POINTS {numPoints} double");
            foreach (var n in orderedNodes)
            {
                // MSolve nodes  3D; 
                var x = n.X;
                var y = n.Y;
                var z = n.Z;
                writer.WriteLine($"{x.ToString("G17", CultureInfo.InvariantCulture)} " +
                                 $"{y.ToString("G17", CultureInfo.InvariantCulture)} " +
                                 $"{z.ToString("G17", CultureInfo.InvariantCulture)}");
            }

            // 2) Cells (only supported element node counts)
            var supportedCells = new List<(int vtkType, int[] conn)>();

            foreach (var elem in elementsDictionary.Values.OrderBy(e => e.ID))
            {
                var elemNodes = elem.Nodes;
                if (elemNodes == null) continue;

                int n = elemNodes.Count;
                if (!TryBuildVtkCell(elemNodes, out int vtkType, out int[] vtkConnectivity))
                {
                    // Skip unsupported elements (eg cohesive elements)
                    continue;
                }

                supportedCells.Add((vtkType, vtkConnectivity));
            }

            int numCells = supportedCells.Count;
            int totalSize = supportedCells.Sum(c => c.conn.Length + 1);

            writer.WriteLine($"CELLS {numCells} {totalSize}");
            foreach (var cell in supportedCells)
            {
                writer.Write(cell.conn.Length.ToString(CultureInfo.InvariantCulture));
                for (int i = 0; i < cell.conn.Length; ++i)
                {
                    writer.Write(" ");
                    writer.Write(cell.conn[i].ToString(CultureInfo.InvariantCulture));
                }
                writer.WriteLine();
            }

            writer.WriteLine($"CELL_TYPES {numCells}");
            foreach (var cell in supportedCells)
            {
                writer.WriteLine(cell.vtkType.ToString(CultureInfo.InvariantCulture));
            }

            meshWritten = true;
        }

        public void WriteVectorField(string name, IReadOnlyList<double[]> vectors)
        {
            if (!meshWritten) throw new InvalidOperationException("Call WriteMesh() before writing point data.");
            if (vectors == null) throw new ArgumentNullException(nameof(vectors));
            if (vectors.Count != numPoints)
                throw new ArgumentException($"Vector count ({vectors.Count}) must equal number of POINTS ({numPoints}).");

            if (!pointDataWritten)
            {
                writer.WriteLine($"POINT_DATA {numPoints}");
                pointDataWritten = true;
            }

            writer.WriteLine($"VECTORS {SanitizeName(name)} double");
            for (int i = 0; i < numPoints; ++i)
            {
                var v = vectors[i] ?? new double[3];
                double vx = v.Length > 0 ? v[0] : 0.0;
                double vy = v.Length > 1 ? v[1] : 0.0;
                double vz = v.Length > 2 ? v[2] : 0.0;
                writer.WriteLine($"{vx.ToString("G17", CultureInfo.InvariantCulture)} " +
                                 $"{vy.ToString("G17", CultureInfo.InvariantCulture)} " +
                                 $"{vz.ToString("G17", CultureInfo.InvariantCulture)}");
            }
        }

        public void WriteScalarField(string name, IReadOnlyList<double> scalars)
        {
            if (!meshWritten) throw new InvalidOperationException("Call WriteMesh() before writing point data.");
            if (scalars == null) throw new ArgumentNullException(nameof(scalars));
            if (scalars.Count != numPoints)
                throw new ArgumentException($"Scalar count ({scalars.Count}) must equal number of POINTS ({numPoints}).");

            if (!pointDataWritten)
            {
                writer.WriteLine($"POINT_DATA {numPoints}");
                pointDataWritten = true;
            }

            writer.WriteLine($"SCALARS {SanitizeName(name)} double 1");
            writer.WriteLine("LOOKUP_TABLE default");
            for (int i = 0; i < numPoints; ++i)
                writer.WriteLine(scalars[i].ToString("G17", CultureInfo.InvariantCulture));
        }

        private bool TryBuildVtkCell(IReadOnlyList<INode> elemNodes, out int vtkType, out int[] vtkConn)
        {
            vtkType = -1;
            vtkConn = Array.Empty<int>();

            int n = elemNodes.Count;

            // Map element node IDs -> VTK point indices
            int[] msIndices = new int[n];
            for (int i = 0; i < n; ++i)
            {
                int nodeId = elemNodes[i].ID;
                if (!nodeIdToVtkIndex.TryGetValue(nodeId, out int vtkPointIndex))
                {
                    throw new KeyNotFoundException($"Node ID {nodeId} was not found in the POINTS list.");
                }
                msIndices[i] = vtkPointIndex;
            }

            // Decide VTK type by node count, and reorder if needed.
            // The reorderings below match how your SurfaceMeshOffsetter1 constructs Wedge15 and Hexa20.
            if (n == 6)
            {
                // Quadratic triangle: (0,1,2) corners + (3,4,5) midsides
                vtkType = 22; // VTK_QUADRATIC_TRIANGLE
                vtkConn = new[] { msIndices[0], msIndices[1], msIndices[2], msIndices[3], msIndices[4], msIndices[5] };
                return true;
            }
            if (n == 8)
            {
                // Quadratic quad: (0..3) corners + (4..7) midsides
                vtkType = 23; // VTK_QUADRATIC_QUAD
                vtkConn = new[]
                {
                    msIndices[0], msIndices[1], msIndices[2], msIndices[3],
                    msIndices[4], msIndices[5], msIndices[6], msIndices[7]
                };
                return true;
            }
            if (n == 15)
            {
                // VTK wedge15 order:
                // 0,1,2 bottom corners
                // 3,4,5 top corners
                // 6 (0-1), 7 (1-2), 8 (2-0),
                // 9 (3-4), 10 (4-5), 11 (5-3),
                // 12 (0-3), 13 (1-4), 14 (2-5)
                //
                //  MSolve construction order (SurfaceMeshOffsetter1) 
                // 0 1 2 | 3 4 5 | 6(0-1) 7(0-2) 8(0-3) 9(1-2) 10(1-4) 11(2-5) 12(3-4) 13(3-5) 14(4-5)
                vtkType = 26; // VTK_QUADRATIC_WEDGE
                int[] map = new[] { 0, 1, 2, 3, 4, 5, 6, 9, 7, 12, 14, 13, 8, 10, 11 };
                vtkConn = map.Select(i => msIndices[i]).ToArray();
                return true;
            }
            if (n == 20)
            {
                // VTK hexa20 order:
                // corners 0..7 then edges:
                // 8(0-1), 9(1-2), 10(2-3), 11(3-0),
                // 12(4-5), 13(5-6), 14(6-7), 15(7-4),
                // 16(0-4), 17(1-5), 18(2-6), 19(3-7)
                //
                // MSolve construction order (SurfaceMeshOffsetter1 CreateHexa20NodeData) is:
                // corners 0..7 then:
                // 8(0-1), 9(3-0), 10(0-4), 11(1-2), 12(1-5), 13(2-3), 14(2-6), 15(3-7),
                // 16(4-5), 17(7-4), 18(5-6), 19(6-7)
                vtkType = 25; // VTK_QUADRATIC_HEXAHEDRON
                int[] map = new[] { 0, 1, 2, 3, 4, 5, 6, 7, 8, 11, 13, 9, 16, 18, 19, 17, 10, 12, 14, 15 };
                vtkConn = map.Select(i => msIndices[i]).ToArray();
                return true;
            }

            return false;
        }

        private static string SanitizeName(string name)
        {
            if (string.IsNullOrWhiteSpace(name)) return "field";
            // Legacy VTK dislikes spaces in names in some readers.
            return new string(name.Where(ch => char.IsLetterOrDigit(ch) || ch == '_' || ch == '-').ToArray());
        }

        public void Dispose()
        {
            writer?.Flush();
            writer?.Dispose();
        }
    }
}
