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
    public class TutorialShell8CChannelBeamExample
    {
        private const double length = 1258d;
        private const double beam = 35.8;
        // Needed only for checking the configuration of ξ-η system
        private enum BeamSide
        {
            Flange,
            WebRight,
            WebLeft
        }

        public static Model CreateModel()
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
            // Needed only for checking the configuration of ξ-η system
            var web1V1 = new List<double[]>();
            var web2V1 = new List<double[]>();
            var flangeV1 = new List<double[]>();
            var web1V2 = new List<double[]>();
            var web2V2 = new List<double[]>();
            var flangeV2 = new List<double[]>();
            double magnitudeV1, magnitudeV2;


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
                tk_shell_plate = 5.0;
                var side = BeamSide.Flange; // Needed only for checking the configuration of ξ-η system
                //na allaksw ta conditionals
                //ena if an eimai se enan apo tous 2 kormous (anagnwrize se poion apo tin y syntetagmeni) kai allo ena else an eimai stin flantza opou tha dinw to paxos.
                if (elementData.shell8Normals[i][1] == 1)
                {
                    side = BeamSide.WebLeft; // Needed only for checking the configuration of ξ-η system
                    tk_shell_plate = 4.2;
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
                    side = BeamSide.WebRight; // Needed only for checking the configuration of ξ-η system
                    tk_shell_plate = 4.2;
                    for (int j = 0; j < 8; j++)
                    {
                        var node = model.NodesDictionary[elementData.shell8Data[i, j + 1]];
                        if (Math.Abs(node.Y) < 1e-6 && Math.Abs(node.Z - 17.5) < 1e-6)
                        {
                            rotationOverrides[j] = ShellRotationOverride.BreakRotationY;
                        }
                    }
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
                    new ShellElasticMaterial3D(youngModulus: 207000d, poissonRation: 0.3, shearCorrectionCoefficientK: 5 / 6d),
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
                // Needed only for checking the configuration of ξ-η system
                var v1 = new double[3] { element.Nodes[0].X - element.Nodes[1].X, element.Nodes[0].Y - element.Nodes[1].Y, element.Nodes[0].Z - element.Nodes[1].Z };
                magnitudeV1 = Math.Sqrt(Math.Pow(v1[0], 2) + Math.Pow(v1[1], 2) + Math.Pow(v1[2], 2));
                v1[0] = v1[0] / magnitudeV1;
                v1[1] = v1[1] / magnitudeV1;
                v1[2] = v1[2] / magnitudeV1;

                var v2 = new double[3] { element.Nodes[4].X - element.Nodes[6].X, element.Nodes[4].Y - element.Nodes[6].Y, element.Nodes[4].Z - element.Nodes[6].Z };
                magnitudeV2 = Math.Sqrt(Math.Pow(v2[0], 2) + Math.Pow(v2[1], 2) + Math.Pow(v2[2], 2));
                v2[0] = v2[0] / magnitudeV2;
                v2[1] = v2[1] / magnitudeV2;
                v2[2] = v2[2] / magnitudeV2;

                switch (side)
                {
                    case BeamSide.Flange:
                        flangeV1.Add(v1);
                        flangeV2.Add(v2);
                        break;
                    case BeamSide.WebRight:
                        web1V1.Add(v1);
                        web1V2.Add(v2);
                        break;
                    case BeamSide.WebLeft:
                        //V1,V2
                        web2V1.Add(v1);
                        web2V2.Add(v2);
                        break;
                }

                model.ElementsDictionary.Add(element.ID, element);
                model.SubdomainsDictionary[0].Elements.Add(element);
            }

            var constraintsBuilder = new ConstraintsBuilder(model);
            double tolerance = 1e-6;

            var constraints = new List<INodalDisplacementBoundaryCondition>();

            List<int> loadedSectionNodeIds = new List<int>();
            int loadedNodeId = 0;
            foreach (var entry in model.NodesDictionary)
            {
                int id = entry.Key;
                var node = entry.Value;

                if (Math.Abs(node.X) < tolerance || Math.Abs(node.X - length) < tolerance)
                {
                    constraints.Add(new NodalDisplacement(node, StructuralDof.TranslationX, amount: 0d));
                    constraints.Add(new NodalDisplacement(node, StructuralDof.TranslationY, amount: 0d));
                    constraints.Add(new NodalDisplacement(node, StructuralDof.TranslationZ, amount: 0d));
                }

                if (Math.Abs(node.X - 630d) < tolerance)
                {
                    loadedSectionNodeIds.Add(id);
                    if (Math.Abs(node.Y - 17.9) < tolerance)
                    {
                        loadedNodeId = id;
                    }
                }

            }

            // 2. Application of MPCs
            int ConstNode = loadedSectionNodeIds[0];

            foreach (int slaveNodeId in loadedSectionNodeIds)
            {
                // Avoiding to apply constraint of const node with itself
                if (slaveNodeId == ConstNode) continue;

                constraintsBuilder.ApplyConstraintsAtNodes(ConstNode, slaveNodeId, new List<(StructuralDof dof1, StructuralDof dof2, double penalty1, double penalty2)>()
                {
                    (StructuralDof.TranslationX, StructuralDof.TranslationX, 1, -1),
                    (StructuralDof.TranslationY, StructuralDof.TranslationY, 1, -1),
                    (StructuralDof.TranslationZ, StructuralDof.TranslationZ, 1, -1),
                });
            }

            model.BoundaryConditions.Add(new StructuralBoundaryConditionSet(
                constraints,
                new[]
                {
                    new NodalLoad(model.NodesDictionary[loadedNodeId], StructuralDof.TranslationZ, amount: -500d)
                }
            ));

            return model;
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
