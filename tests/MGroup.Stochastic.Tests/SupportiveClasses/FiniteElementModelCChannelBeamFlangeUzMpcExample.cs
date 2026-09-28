using MGroup.Constitutive.Structural;
using MGroup.Constitutive.Structural.BoundaryConditions;
using MGroup.Constitutive.Structural.Continuum;
using MGroup.Constitutive.Structural.Shells;
using MGroup.Constitutive.Structural.Transient;
using MGroup.FEM.Structural.Continuum;
using MGroup.FEM.Structural.Shells;
using MGroup.MSolve.Discretization;
using MGroup.MSolve.Discretization.Dofs;
using MGroup.MSolve.Discretization.Entities;
using MGroup.MSolve.Numerics.Integration.Quadratures;
using MGroup.NumericalAnalyzers;
using MGroup.NumericalAnalyzers.Discretization.NonLinear;
using MGroup.NumericalAnalyzers.Logging;
using MGroup.Solvers.Direct;
using MGroup.Solvers.DofOrdering;
using MGroup.Solvers.DofOrdering.Reordering;
using MGroup.Stochastic.Tests.Commons;
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using static MGroup.FEM.Structural.Shells.Shell8NonLinear;

namespace MGroup.Stochastic.Tests.SupportiveClasses
{

	public class FiniteElementModelCChannelBeamFlangeUzMpcExample
    {
        private const double length = 1258d;
        private const double beam = 35.8;
        private const double hWeb = 17.5;
        private const double zCent = 13.1744350282;

        // Rosette sampling points: one element and one Gauss point per rosette.
        // Gauss point index for GaussLegendre3D(2,2,3): index = 4*iZeta + 2*iEta + iXi.
        // Indices 8-11 lie on the top layer (zeta = +c).
        private const int leftRosetteElementId = 432;
        private const int leftRosetteGaussPoint = 10;
        private const int rightRosetteElementId = 1039;
        private const int rightRosetteGaussPoint = 10;

        public double[] CreateModel(double[] parameters)
		{
            var model = new Model();
            model.SubdomainsDictionary.Add(key: 0, new Subdomain(id: 0));

            string nodeTxtPath = MeshFileLocator.GetPath("N_AR_1.txt");
            string elemTxtPath = MeshFileLocator.GetPath("E_AR_1.txt");

            double[,] nodeData = ReadNodeDataFromTxt(nodeTxtPath);
            var elementData = ReadShell8AndShell6FromTxt(elemTxtPath);
            int[,] shell8Txt = elementData.shell8Data;

            double pL = parameters[0];
            double pR = parameters[1];
            double xL = parameters[2];
            double xR = parameters[3];

            for (var i = 0; i < nodeData.GetLength(0); i++)
            {
                model.NodesDictionary.Add(i + 1, new Node(id: i + 1, x: nodeData[i, 0], y: nodeData[i, 1], z: nodeData[i, 2]));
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
                        if (Math.Abs(node.Y - 35.8) < 1e-6 && Math.Abs(node.Z - hWeb) < 1e-6)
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

            var constraintsBuilder = new ConstraintsBuilder(model);
            double tolerance = 1e-6;

            var constraints = new List<INodalDisplacementBoundaryCondition>();

            List<int> leftLoadedFlangeNodeIds = new List<int>();
            List<int> rightLoadedFlangeNodeIds = new List<int>();
            int leftLoadedNodeId = -1;
            int rightLoadedNodeId = -1;

            // X coordinates of the nodes on the load line (top plate, mid-width)
            var loadLineXs = model.NodesDictionary.Values
                .Where(n => Math.Abs(n.Z - hWeb) < tolerance && Math.Abs(n.Y - beam / 2) < tolerance)
                .Select(n => n.X)
                .Distinct()
                .ToList();

            // Snap the proposed load positions to the nearest mesh node
            double xLmesh = loadLineXs.OrderBy(x => Math.Abs(x - xL)).First();
            double xRmesh = loadLineXs.OrderBy(x => Math.Abs(x - xR)).First();

            //finding z which is nearest to the neutral axis (zCent) at x=0, to apply UX constraint only on that node
            var nodesAtX0 = model.NodesDictionary.Values.Where(n => Math.Abs(n.X) < tolerance).ToList();
            double zNearest = nodesAtX0.OrderBy(n => Math.Abs(n.Z - zCent)).First().Z;

            foreach (var entry in model.NodesDictionary)
            {
                int id = entry.Key;
                var node = entry.Value;

                // Both ends: UY, UZ, ROTX, ROTZ fixed on all nodes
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

                if (Math.Abs(node.X - xLmesh) < tolerance)
                {
                    if (Math.Abs(node.Z - hWeb) < tolerance)
                    {
                        leftLoadedFlangeNodeIds.Add(id);
                    }
                    if (Math.Abs(node.Y - beam / 2) < tolerance)
                    {
                        leftLoadedNodeId = id;
                    }
                }

                if (Math.Abs(node.X - xRmesh) < tolerance)
                {
                    if (Math.Abs(node.Z - hWeb) < tolerance)
                    {
                        rightLoadedFlangeNodeIds.Add(id);
                    }
                    if (Math.Abs(node.Y - beam / 2) < tolerance)
                    {
                        rightLoadedNodeId = id;
                    }
                }

            }

            var validNodes = model.NodesDictionary.Keys.ToList();

            // Application of MPCs
            // Master nodes are the nodes where the loads are applied (leftLoadedNodeId, rightLoadedNodeId)
            foreach (int slaveNodeId in leftLoadedFlangeNodeIds)
            {
                // Avoiding to apply constraint of const node with itself
                if (slaveNodeId == leftLoadedNodeId) continue;

                constraintsBuilder.ApplyConstraintsAtNodes(leftLoadedNodeId, slaveNodeId, new List<(StructuralDof dof1, StructuralDof dof2, double penalty1, double penalty2)>()
                {
                    //(StructuralDof.TranslationX, StructuralDof.TranslationX, 1, -1),
                    //(StructuralDof.TranslationY, StructuralDof.TranslationY, 1, -1),
                    (StructuralDof.TranslationZ, StructuralDof.TranslationZ, 1, -1)
                });
            }

            foreach (int slaveNodeId in rightLoadedFlangeNodeIds)
            {
                // Avoiding to apply constraint of const node with itself
                if (slaveNodeId == rightLoadedNodeId) continue;

                constraintsBuilder.ApplyConstraintsAtNodes(rightLoadedNodeId, slaveNodeId, new List<(StructuralDof dof1, StructuralDof dof2, double penalty1, double penalty2)>()
                {
                    //(StructuralDof.TranslationX, StructuralDof.TranslationX, 1, -1),
                    //(StructuralDof.TranslationY, StructuralDof.TranslationY, 1, -1),
                    (StructuralDof.TranslationZ, StructuralDof.TranslationZ, 1, -1)
                });
            }

            // Dummy (Lagrange multiplier) nodes of the MPCs: each MPC element has 1 equation (UZ),
            // which uses the dummy's TranslationX. The unused TranslationY, TranslationZ are fixed,
            // otherwise two zero rows/columns occur and the matrix is singular.
            // If the number of MPC equations changes, this loop must change too (3 eq: fix nothing, 1 eq: fix Y and Z).
            var validNodeSet = new HashSet<int>(validNodes);
            foreach (var node in model.NodesDictionary.Values.Where(n => !validNodeSet.Contains(n.ID)))
            {
                constraints.Add(new NodalDisplacement(node, StructuralDof.TranslationY, amount: 0d));
                constraints.Add(new NodalDisplacement(node, StructuralDof.TranslationZ, amount: 0d));
            }

            var loads = new List<INodalLoadBoundaryCondition>()
            {
                new NodalLoad(model.NodesDictionary[leftLoadedNodeId], StructuralDof.TranslationZ, amount: -pL),
                new NodalLoad(model.NodesDictionary[rightLoadedNodeId], StructuralDof.TranslationZ, amount: -pR)
            };

            model.BoundaryConditions.Add(new StructuralBoundaryConditionSet(constraints, loads));

            // Enable strain logging only on the two rosette elements
            var leftElement = (Shell8NonLinear)model.ElementsDictionary[leftRosetteElementId];
            var rightElement = (Shell8NonLinear)model.ElementsDictionary[rightRosetteElementId];
            leftElement.logStrains = true;
            rightElement.logStrains = true;

            SolveModel(model);

            // Feature vector in the same order as the paper: {exx_L, eyy_L, gxy_L, exx_R, eyy_R, gxy_R}
            var left = GetStrains(leftElement, leftRosetteGaussPoint);
            var right = GetStrains(rightElement, rightRosetteGaussPoint);
            return new double[] { left[0], left[1], left[2], right[0], right[1], right[2] };
        }

        private static void SolveModel(Model model)
        {
            var solverFactory = new SuiteSparseSolver.Factory()
            {
                DofOrderer = new DofOrderer(new NodeMajorDofOrderingStrategy(), new NodeMajorReordering())
            };
            var algebraicModel = solverFactory.BuildAlgebraicModel(model);
            var solver = solverFactory.BuildSolver(algebraicModel);
            var problem = new ProblemStructural(model, algebraicModel);

            var loadControlAnalyzer = new LoadControlAnalyzer.Builder(algebraicModel, solver, problem, numIncrements: 1)
            {
                ResidualTolerance = 1E-3,
                MaxIterationsPerIncrement = 100,
                NumIterationsForMatrixRebuild = 1
            }.Build();
            var staticAnalyzer = new StaticAnalyzer(algebraicModel, problem, loadControlAnalyzer);

            staticAnalyzer.Initialize();
            staticAnalyzer.Solve();
        }

        // Returns {exx, eyy, gxy} in microstrain at the given Gauss point.
        // Strain vector per Gauss point: [E11, E22, E33, 2E12, 2E23, 2E31] in global Cartesian axes.
        // Index 3 is the engineering shear strain (gxy = 2*exy).
        private static double[] GetStrains(Shell8NonLinear element, int gaussPoint)
        {
            const double toMicrostrain = 1e6;
            var strains = element.lastConvergedStrains[gaussPoint];
            return new double[] { toMicrostrain * strains[0], toMicrostrain * strains[1], toMicrostrain * strains[3] };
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
