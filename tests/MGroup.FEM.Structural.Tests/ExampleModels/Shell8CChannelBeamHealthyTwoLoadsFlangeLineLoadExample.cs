using MGroup.Constitutive.Structural;
using MGroup.Constitutive.Structural.BoundaryConditions;
using MGroup.Constitutive.Structural.Shells;
using MGroup.FEM.Structural.Shells;
using MGroup.FEM.Structural.Tests.Commons;
using MGroup.MSolve.Discretization.Dofs;
using MGroup.MSolve.Discretization.Entities;
using MGroup.MSolve.Numerics.Integration.Quadratures;
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using static MGroup.FEM.Structural.Shells.Shell8NonLinear;

namespace MGroup.FEM.Structural.Tests.ExampleModels
{
    // Same as Shell8CChannelBeamHealthyTwoLoadsExample (same mesh, elements, material and supports), but each load
    // is applied as a line load across the flange width (z = hWeb, 0 <= y <= beam) at x = xL / xR,
    // converted to equivalent nodal forces by integrating along the quadratic element edges.
    public class Shell8CChannelBeamHealthyTwoLoadsFlangeLineLoadExample
    {
        private const double length = 1258d;
        private const double beam = 35.8;
        private const double hWeb = 17.5;
        private const double zCent = 13.55444785;
        private const double xL = 595d;
        private const double xR = 998d;
        private const double pLeft = -7.5*9.81;
        private const double pRight = -20 * 9.81;

        public static (Model model, List<int> validNodes) CreateModel()
        {
            var model = new Model();
            model.SubdomainsDictionary.Add(key: 0, new Subdomain(id: 0));

            string nodeTxtPath = MeshFileLocator.GetPath("N_AR_1.txt");
            string elemTxtPath = MeshFileLocator.GetPath("E_AR_1.txt");

            double[,] nodeCoords = ReadNodeDataFromTxt(nodeTxtPath);
            var elementData = ReadShell8AndShell6FromTxt(elemTxtPath);
            int[,] shell8Txt = elementData.shell8Data;


            for (var i = 0; i < nodeCoords.GetLength(0); i++)
            {
                model.NodesDictionary.Add(i + 1, new Node(id: i + 1, x: nodeCoords[i, 0], y: nodeCoords[i, 1], z: nodeCoords[i, 2]));
            }

            var tk_shell_plate = 0d;

            for (var i = 0; i < elementData.shell8Data.GetLength(0); i++)
            {
                var rotationOverrides = new ShellRotationOverride[]
                {
                    ShellRotationOverride.None, 
                    ShellRotationOverride.None,
                    ShellRotationOverride.None, 
                    ShellRotationOverride.None,
                    ShellRotationOverride.None, 
                    ShellRotationOverride.None,
                    ShellRotationOverride.None, 
                    ShellRotationOverride.None
                };
                var elementDirectionVectorV1 = new double[3];
                var elementDirectionVectorV2 = new double[3];
                if (elementData.shell8Normals[i][1] == 1)
                {
                    tk_shell_plate = 4.2;
                    //elementDirectionVectorV1 = new double[] { -1, 0, 0 };
                    //elementDirectionVectorV2 = new double[] { 0, 0, 1 };
                    for (int j = 0; j < 8; j++)
                    {
                        var node = model.NodesDictionary[elementData.shell8Data[i, j + 1]];
                        if (Math.Abs(node.Y-35.8) < 1e-6 && Math.Abs(node.Z - hWeb) < 1e-6)
                        {
                            rotationOverrides[j] = ShellRotationOverride.BreakRotationY;
                        }
                    }


                }
                else if (elementData.shell8Normals[i][1] == -1)
                {
                    tk_shell_plate = 4.2;
                    //elementDirectionVectorV1 = new double[] { -1, 0, 0 };
                    //elementDirectionVectorV2 = new double[] { 0, 0, -1 };
                    for (int j = 0; j < 8; j++)
                    {
                        var node = model.NodesDictionary[elementData.shell8Data[i, j + 1]];
                        if (Math.Abs(node.Y) < 1e-6 && Math.Abs(node.Z - hWeb) < 1e-6)
                        {
                            rotationOverrides[j] = ShellRotationOverride.BreakRotationY;
                        }
                    }
                }
                else if (elementData.shell8Normals[i][2] == 1)
                {
                    tk_shell_plate = 5d;
                    //elementDirectionVectorV1 = new double[] { -1, 0, 0 };
                    //elementDirectionVectorV2 = new double[] { 0, -1, 0 };
                }


                var element = new Shell8NonLinear(
                    new[]
                    {
                        model.NodesDictionary[elementData.shell8Data[i, 0 + 1]],
                        model.NodesDictionary[elementData.shell8Data[i, 1 + 1]],
                        model.NodesDictionary[elementData.shell8Data[i, 2 + 1]],
                        model.NodesDictionary[elementData.shell8Data[i, 3 + 1]],
                        model.NodesDictionary[elementData.shell8Data[i, 4 + 1]],
                        model.NodesDictionary[elementData.shell8Data[i, 5 + 1]],
                        model.NodesDictionary[elementData.shell8Data[i, 6 + 1]],
                        model.NodesDictionary[elementData.shell8Data[i, 7 + 1]]
                    },
                    new ShellElasticMaterial3D(youngModulus: 197000d, poissonRation: 0.3, shearCorrectionCoefficientK: 5 / 6d),
                    GaussLegendre3D.GetQuadratureWithOrder(orderXi: 2, orderEta: 2, orderZeta: 3)
                )
                {
                    ID = i + 1,
                    oVn_i = new double[][] {
                        elementData.shell8Normals[i],
                        elementData.shell8Normals[i],
                        elementData.shell8Normals[i],
                        elementData.shell8Normals[i],
                        elementData.shell8Normals[i],
                        elementData.shell8Normals[i],
                        elementData.shell8Normals[i],
                        elementData.shell8Normals[i]
                    },
                    tk = new double[] {
                        tk_shell_plate,
                        tk_shell_plate,
                        tk_shell_plate,
                        tk_shell_plate,
                        tk_shell_plate,
                        tk_shell_plate,
                        tk_shell_plate,
                        tk_shell_plate
                    },

                    RotationOverrides = rotationOverrides
                    };

                model.ElementsDictionary.Add(element.ID, element);
                model.SubdomainsDictionary[0].Elements.Add(element);
            }

            double tolerance = 1e-6;

            var constraints = new List<INodalDisplacementBoundaryCondition>();

            //finding z which is nearest to the neutral axis (zCent) at x=0, to apply UX constraint only on that node
            var nodesAtX0 = model.NodesDictionary.Values.Where(n => Math.Abs(n.X) < tolerance).ToList();
            double zNearest = nodesAtX0.OrderBy(n => Math.Abs(n.Z - zCent)).First().Z;

            foreach (var entry in model.NodesDictionary)
            {
                int id = entry.Key;
                var node = entry.Value;

                // Both ends: UY, UZ fixed on all nodes
                if (Math.Abs(node.X) < tolerance || Math.Abs(node.X - length) < tolerance)
                {
                    constraints.Add(new NodalDisplacement(node, StructuralDof.TranslationY, amount: 0d));
                    constraints.Add(new NodalDisplacement(node, StructuralDof.TranslationZ, amount: 0d));
                }

                // Left end only: UX fixed at the nodes closest to the neutral axis
                if (Math.Abs(node.X) < tolerance && Math.Abs(node.Z - zNearest) < tolerance)
                {
                    constraints.Add(new NodalDisplacement(node, StructuralDof.TranslationX, amount: 0d));
                }
            }

            var validNodes = model.NodesDictionary.Keys.ToList();

            // No MPCs: each load is a uniform line load q = P / beam across the flange width at x = xL or xR (z = hWeb),
            // converted to equivalent nodal forces in TranslationZ.
            var leftLoads = CreateFlangeLineLoad(model, xL, pLeft);
            var rightLoads = CreateFlangeLineLoad(model, xR, pRight);

            PrintLineLoad("Left", xL, pLeft, leftLoads);
            PrintLineLoad("Right", xR, pRight, rightLoads);

            model.BoundaryConditions.Add(new StructuralBoundaryConditionSet(
                constraints,
                leftLoads.Concat(rightLoads).ToArray()
            ));

            return (model, validNodes);
        }

        // Converts a line load acting in Z across the flange width (z = hWeb, 0 <= y <= beam) at the given x into
        // equivalent nodal forces. The line must follow element edges, which are integrated as 3-node quadratic edges
        // [0,1,2], [2,3,4], ... with 3-point Gauss quadrature. lineLoad is q(y) (force per unit length); if null,
        // the uniform q = totalLoad / beam is used. Any q(y) must integrate to totalLoad over the width.
        public static List<NodalLoad> CreateFlangeLineLoad(Model model, double x, double totalLoad, Func<double, double> lineLoad = null)
        {
            double tolerance = 1e-6;
            if (lineLoad == null)
            {
                lineLoad = y => totalLoad / beam;
            }

            var lineNodes = model.NodesDictionary.Values
                .Where(n => Math.Abs(n.X - x) < tolerance && Math.Abs(n.Z - hWeb) < tolerance && n.Y > -tolerance && n.Y < beam + tolerance)
                .OrderBy(n => n.Y)
                .ToList();

            if (lineNodes.Count < 3 || lineNodes.Count % 2 == 0)
            {
                throw new InvalidOperationException(
                    $"Found {lineNodes.Count} flange nodes at x = {x}. An odd count >= 3 is required to form 3-node quadratic edges.");
            }

            var shellElements = model.ElementsDictionary.Values.OfType<Shell8NonLinear>().ToList();
            var gaussPoints = GaussLegendre1D.GetQuadratureWithOrder(3).IntegrationPoints;
            var nodalForces = new Dictionary<int, double>();

            for (int e = 0; e + 2 < lineNodes.Count; e += 2)
            {
                var edgeNodes = new[] { lineNodes[e], lineNodes[e + 1], lineNodes[e + 2] };

                // x must lie on a row of corner nodes: the two end nodes must be adjacent corners of a Shell8 element
                // and the middle node must be the midside node between them.
                if (!IsShell8Edge(shellElements, edgeNodes[0], edgeNodes[1], edgeNodes[2]))
                {
                    throw new InvalidOperationException(
                        $"Nodes {edgeNodes[0].ID}, {edgeNodes[1].ID}, {edgeNodes[2].ID} at x = {x} do not form an element edge " +
                        "(corner - midside - corner). The load line must lie on a row of element corner nodes.");
                }

                var edgeForces = new double[3];
                foreach (var gp in gaussPoints)
                {
                    double xi = gp.Xi;
                    double[] N = { xi * (xi - 1) / 2, 1 - xi * xi, xi * (xi + 1) / 2 };
                    double[] dN = { xi - 0.5, -2 * xi, xi + 0.5 };

                    double y = 0d;
                    double dy_dxi = 0d;
                    for (int i = 0; i < 3; i++)
                    {
                        y += N[i] * edgeNodes[i].Y;
                        dy_dxi += dN[i] * edgeNodes[i].Y;
                    }

                    double J = Math.Abs(dy_dxi);
                    double q = lineLoad(y);
                    for (int i = 0; i < 3; i++)
                    {
                        edgeForces[i] += N[i] * q * J * gp.Weight;
                    }
                }

                // Shared corner nodes accumulate contributions from both adjacent edges
                for (int i = 0; i < 3; i++)
                {
                    nodalForces.TryGetValue(edgeNodes[i].ID, out double current);
                    nodalForces[edgeNodes[i].ID] = current + edgeForces[i];
                }
            }

            double sum = nodalForces.Values.Sum();
            if (Math.Abs(sum - totalLoad) > 1e-9 * Math.Max(1d, Math.Abs(totalLoad)))
            {
                throw new InvalidOperationException(
                    $"Equivalent nodal forces at x = {x} sum to {sum}, but the total load is {totalLoad}.");
            }

            return lineNodes
                .Select(n => new NodalLoad(n, StructuralDof.TranslationZ, amount: nodalForces[n.ID]))
                .ToList();
        }

        private static bool IsShell8Edge(IEnumerable<Shell8NonLinear> elements, INode corner1, INode midside, INode corner2)
        {
            // Shell8 node ordering: corners 0-3, then midside node 4 + i lies between corners i and (i + 1) % 4.
            foreach (var element in elements)
            {
                for (int i = 0; i < 4; i++)
                {
                    int a = element.Nodes[i].ID;
                    int b = element.Nodes[(i + 1) % 4].ID;
                    bool cornersMatch = (a == corner1.ID && b == corner2.ID) || (a == corner2.ID && b == corner1.ID);
                    if (cornersMatch && element.Nodes[4 + i].ID == midside.ID)
                    {
                        return true;
                    }
                }
            }

            return false;
        }

        private static void PrintLineLoad(string name, double x, double totalLoad, IEnumerable<NodalLoad> loads)
        {
            Console.WriteLine($"{name} line load at x = {x.ToString(CultureInfo.InvariantCulture)}, P = {totalLoad.ToString(CultureInfo.InvariantCulture)}");
            Console.WriteLine("  NodeID        y            Fz");
            foreach (var load in loads)
            {
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "  {0,6}  {1,10:F4}  {2,14:E6}", load.Node.ID, load.Node.Y, load.Amount));
            }

            Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "  Sum Fz = {0:E6}", loads.Sum(l => l.Amount)));
        }

        // Copied unchanged from Shell8CChannelBeamHealthyTwoLoadsExample; not regenerated for the line load.
        public static IReadOnlyList<double[]> GetExpectedDisplacements()
        {
            var expectedDisplacements = new double[4][];

            // MIKRH AKRIVEIA TWN GAUSS POINT
            //expectedDisplacements[0] = new Dictionary<int, double> {
            //{ 0,1.341690670391555900e-21 }, {11,5.426715620119622300e-22 }, {23,3.510351163876216100e-19 }, {35,6.417697126233693400e-23 }, {47,9.703818759449350300e-06 }};
            //expectedDisplacements[1] = new Dictionary<int, double> {
            //{ 0,-1.766631410417230800e-10 }, {11,-1.766623168621910600e-10 }, {23,-1.384381502841035000e-16 }, {35,6.203787968704410500e-17 }, {47,9.703818433005175000e-06 }};
            //expectedDisplacements[2] = new Dictionary<int, double> {
            //{ 0,-5.299892610611580200e-10 }, {11,-5.299884368826366100e-10 }, {23,-1.389870365102331700e-16 }, {35,6.203729982771704200e-17 }, {47,1.940763607980495300e-05 }};
            //expectedDisplacements[3] = new Dictionary<int, double> {
            //{ 0,-7.066521335188173400e-10 }, {11,-7.066513887514916600e-10 }, {23,6.902764393184828500e-16 }, {35,-6.400975456584840300e-20 }, {47,1.940763490956924100e-05 }};

            // MEGALH AKRIVEIA TWN GAUSS POINT
            expectedDisplacements[0] = new double[] {
                -2.609907246226515400e-22, 1.413528855321975800e-22, -2.458757134937532800e-19, 2.289334051771179900e-22, 9.703818759449467200e-06 };
            expectedDisplacements[1] = new double[] {
                -1.766635527587974300e-10, -1.766634689918627600e-10, 9.157257237104792300e-17, -2.559311444145733000e-16, 9.703818432907000400e-06 };
            expectedDisplacements[2] = new double[] {
                -5.299896727797873100e-10, -5.299895890111070100e-10, 9.124758457251682500e-17, -2.559323845353319000e-16, 1.940763607970688300e-05 };
            expectedDisplacements[3] = new double[] {
                -7.066535263910381200e-10, -7.066531664241640700e-10, 4.128219398586412200e-16, 2.340064775305142000e-18, 1.940763490936303600e-05 };

            return expectedDisplacements;
        }


        public static double[,] ReadNodeDataFromTxt(string filePath)
        {
            var lines = File.ReadAllLines(filePath);
            int nodeCount = lines.Length;

            double[,] nodeData = new double[nodeCount, 3];

            for (int i = 0; i < nodeCount; i++)
            {
                // Split by comma, semicolon, or whitespace
                string[] parts = lines[i].Trim().Split(new[] { ',', ';', ' ', '\t' }, StringSplitOptions.RemoveEmptyEntries);

                double x = double.Parse(parts[2], CultureInfo.InvariantCulture);
                double y = double.Parse(parts[3], CultureInfo.InvariantCulture);
                double z = double.Parse(parts[4], CultureInfo.InvariantCulture);

                nodeData[i, 0] = x;
                nodeData[i, 1] = y;
                nodeData[i, 2] = z;
            }

            return nodeData;
        }


        public static (int[,] shell8Data, double[][] shell8Normals) ReadShell8AndShell6FromTxt(string filePath)
        {
            var lines = File.ReadAllLines(filePath);

            var shell8List = new List<int[]>();
            var shell8Normals = new List<double[]>();

            foreach (var line in lines)
            {
                string[] parts = line.Trim().Split(new[] { ' ', '\t', ',', ';' }, StringSplitOptions.RemoveEmptyEntries);

                int elementID = (int)double.Parse(parts[1], CultureInfo.InvariantCulture);

                // Read full 8-node definition
                int[] fullNodes = new int[8];
                for (int i = 0; i < 8; i++)
                {
                    fullNodes[i] = (int)double.Parse(parts[i + 2], CultureInfo.InvariantCulture);
                }

                // Read normals from last 3 columns
                double nx = double.Parse(parts[10], CultureInfo.InvariantCulture);
                double ny = double.Parse(parts[11], CultureInfo.InvariantCulture);
                double nz = double.Parse(parts[12], CultureInfo.InvariantCulture);
                double[] normal = new double[] { nx, ny, nz };


                var shell8Nodes = new int[9];
                shell8Nodes[0] = elementID;
                for (int i = 0; i < 8; i++) shell8Nodes[i + 1] = fullNodes[i];
                shell8List.Add(shell8Nodes);
                shell8Normals.Add(normal);
            }

            return (To2DArray(shell8List, 9), shell8Normals.ToArray());
        }

        private static int[,] To2DArray(List<int[]> list, int width)
        {
            int[,] array = new int[list.Count, width];
            for (int i = 0; i < list.Count; i++)
                for (int j = 0; j < width; j++)
                    array[i, j] = list[i][j];
            return array;
        }
    }
}
