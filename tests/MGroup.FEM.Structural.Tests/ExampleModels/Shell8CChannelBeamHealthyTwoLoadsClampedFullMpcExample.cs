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
    // Case #1 with the two loads of load case 1:
    // - UX, UY, UZ fixed on all nodes at x = 0 and x = length (no rotations fixed)
    // - full MPCs (UX, UY, UZ) at both loaded sections (x = 595 and x = 998)
    // - loads 7.5 kg and 20 kg (x g) on the flange node at y = beam / 2 of each section
    public class Shell8CChannelBeamHealthyTwoLoadsClampedFullMpcExample
    {
        private const double length = 1258d;
        private const double beam = 35.8;
        private const double g = 9.81;
        private const double leftLoadX = 595d;
        private const double rightLoadX = 998d;
        private const double leftMassKg = 7.5;
        private const double rightMassKg = 20d;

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
                        if (Math.Abs(node.Y-35.8) < 1e-6 && Math.Abs(node.Z - 17.5) < 1e-6)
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
                        if (Math.Abs(node.Y) < 1e-6 && Math.Abs(node.Z - 17.5) < 1e-6)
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

            var constraintsBuilder = new ConstraintsBuilder(model);
            double tolerance = 1e-6;

            var constraints = new List<INodalDisplacementBoundaryCondition>();

            List<int> leftLoadedSectionNodeIds = new List<int>();
            List<int> rightLoadedSectionNodeIds = new List<int>();
            int leftLoadedNodeId = -1;
            int rightLoadedNodeId = -1;

            foreach (var entry in model.NodesDictionary)
            {
                int id = entry.Key;
                var node = entry.Value;

                // Both ends: UX, UY, UZ fixed on all nodes (clamped section, as in case #1)
                if (Math.Abs(node.X) < tolerance || Math.Abs(node.X - length) < tolerance)
                {
                    constraints.Add(new NodalDisplacement(node, StructuralDof.TranslationX, amount: 0d));
                    constraints.Add(new NodalDisplacement(node, StructuralDof.TranslationY, amount: 0d));
                    constraints.Add(new NodalDisplacement(node, StructuralDof.TranslationZ, amount: 0d));
                }

                if (Math.Abs(node.X - leftLoadX) < tolerance)
                {
                    leftLoadedSectionNodeIds.Add(id);
                    if (Math.Abs(node.Y - beam / 2) < tolerance)
                    {
                        leftLoadedNodeId = id;
                    }
                }

                if (Math.Abs(node.X - rightLoadX) < tolerance)
                {
                    rightLoadedSectionNodeIds.Add(id);
                    if (Math.Abs(node.Y - beam / 2) < tolerance)
                    {
                        rightLoadedNodeId = id;
                    }
                }
            }

            var validNodes = model.NodesDictionary.Keys.ToList();

            // Application of MPCs: full (UX, UY, UZ) at both loaded sections.
            // 3 equations per MPC element, so all 3 Lagrange-multiplier DOFs of each dummy node are used
            // and no dummy DOF needs to be fixed.
            var fullMpc = new List<(StructuralDof dof1, StructuralDof dof2, double penalty1, double penalty2)>()
            {
                (StructuralDof.TranslationX, StructuralDof.TranslationX, 1, -1),
                (StructuralDof.TranslationY, StructuralDof.TranslationY, 1, -1),
                (StructuralDof.TranslationZ, StructuralDof.TranslationZ, 1, -1)
            };

            int leftConstNode = leftLoadedSectionNodeIds[0];
            foreach (int slaveNodeId in leftLoadedSectionNodeIds)
            {
                // Avoiding to apply constraint of const node with itself
                if (slaveNodeId == leftConstNode) continue;
                constraintsBuilder.ApplyConstraintsAtNodes(leftConstNode, slaveNodeId, fullMpc);
            }

            int rightConstNode = rightLoadedSectionNodeIds[0];
            foreach (int slaveNodeId in rightLoadedSectionNodeIds)
            {
                // Avoiding to apply constraint of const node with itself
                if (slaveNodeId == rightConstNode) continue;
                constraintsBuilder.ApplyConstraintsAtNodes(rightConstNode, slaveNodeId, fullMpc);
            }

            model.BoundaryConditions.Add(new StructuralBoundaryConditionSet(
                constraints,
                new[]
                {
                    new NodalLoad(model.NodesDictionary[leftLoadedNodeId], StructuralDof.TranslationZ, amount: -leftMassKg * g),
                    new NodalLoad(model.NodesDictionary[rightLoadedNodeId], StructuralDof.TranslationZ, amount: -rightMassKg * g)
                }
            ));

            return (model, validNodes);
        }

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
