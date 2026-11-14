using MGroup.Constitutive.Structural;
using MGroup.Constitutive.Structural.BoundaryConditions;
using MGroup.Constitutive.Structural.Shells;
using MGroup.FEM.Structural.Shells;
using MGroup.LinearAlgebra.Matrices;
using MGroup.MSolve.Discretization.Dofs;
using MGroup.MSolve.Discretization.Entities;
using MGroup.MSolve.Numerics.Integration.Quadratures;
using MGroup.MSolve.Numerics.Interpolation.GaussPointExtrapolation;
using MGroup.MSolve.Solution;
using MGroup.MSolve.Solution.AlgebraicModel;
using MGroup.NumericalAnalyzers;
using MGroup.NumericalAnalyzers.Discretization.NonLinear;
using MGroup.Solvers.AlgebraicModel;
using MGroup.Solvers.Direct;
using MGroup.Solvers.DofOrdering;
using MGroup.Solvers.DofOrdering.Reordering;
using MGroup.Stochastic.Tests.Commons;
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Runtime.ConstrainedExecution;
using static MGroup.FEM.Structural.Shells.Shell8NonLinear;

namespace MGroup.Stochastic.Tests.SupportiveClasses
{
	// Parametric version of Shell8CChannelBeamHealthyTwoLoadsExample (no MPCs):
	// the two loads are applied directly to single flange nodes (y = beam / 2, z = hWeb).
	// Parameters: {P_L [N], P_R [N], X_L [mm], X_R [mm]}.
	// Output: rosette strains in microstrain {exx_L, eyy_L, gxy_L, exx_R, eyy_R, gxy_R},
	// on the outer surface of the flange (zeta = +1), where the rosettes are bonded.
	// Since there are no MPCs, the stiffness matrix does not depend on the parameters (only the load vector does).
	public class FiniteElementModelCChannelBeamTwoLoadsExample
	{
		private const double length = 1258d;
		private const double beam = 35.8;
		private const double hWeb = 17.5;
		private const double zCent = 13.55444785;

		// Rosettes: each one coincides with a corner node shared by 4 flange elements.
		// Gauss point index for GaussLegendre3D(2,2,3): index = 4*iZeta + 2*iEta + iXi.
		// Indices 4-7 lie on the mid layer (zeta = 0) and 8-11 on the top layer (zeta = +c).
		private const double xLeftRosette = 269d;
		private const double yLeftRosette = 11.9;
		private const double xRightRosette = 320d;
		private const double yRightRosette = 23.9;
		private static readonly int[] leftRosetteElementIds = { 432, 996, 378, 985 };
		private static readonly int[] rightRosetteElementIds = { 1039, 1546, 1028, 1502 };

		private ISolver reusableSolver;
        private IAlgebraicModel reusableAlgebraicModel;
		private Model reusableModel;

        public double[] CreateModel(double[] parameters)
		{
			double pL = parameters[0];
			double pR = parameters[1];
			double xL = parameters[2];
			double xR = parameters[3];

			var model = new Model();
			model.SubdomainsDictionary.Add(key: 0, new Subdomain(id: 0));

			string nodeTxtPath = MeshFileLocator.GetPath("N_AR_1.txt");
			string elemTxtPath = MeshFileLocator.GetPath("E_AR_1.txt");

			double[,] nodeCoords = ReadNodeDataFromTxt(nodeTxtPath);
			var elementData = ReadShell8AndShell6FromTxt(elemTxtPath);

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

				if (elementData.shell8Normals[i][1] == 1)
				{
					tk_shell_plate = 4.2;
					for (int j = 0; j < 8; j++)
					{
						var node = model.NodesDictionary[elementData.shell8Data[i, j + 1]];
						if (Math.Abs(node.Y - beam) < 1e-6 && Math.Abs(node.Z - hWeb) < 1e-6)
						{
							rotationOverrides[j] = ShellRotationOverride.BreakRotationY;
						}
					}
				}
				else if (elementData.shell8Normals[i][1] == -1)
				{
					tk_shell_plate = 4.2;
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
					oVn_i = new double[][]
					{
						elementData.shell8Normals[i],
						elementData.shell8Normals[i],
						elementData.shell8Normals[i],
						elementData.shell8Normals[i],
						elementData.shell8Normals[i],
						elementData.shell8Normals[i],
						elementData.shell8Normals[i],
						elementData.shell8Normals[i]
					},
					tk = new double[]
					{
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

			// X coordinates of the nodes on the load line (top plate, mid-width)
			var loadLineXs = model.NodesDictionary.Values
				.Where(n => Math.Abs(n.Z - hWeb) < tolerance && Math.Abs(n.Y - beam / 2) < tolerance)
				.Select(n => n.X)
				.Distinct()
				.ToList();

			// Snap the proposed load positions to the nearest mesh node
			double xLmesh = loadLineXs.OrderBy(x => Math.Abs(x - xL)).First();
			double xRmesh = loadLineXs.OrderBy(x => Math.Abs(x - xR)).First();

			int leftLoadedNodeId = -1;
			int rightLoadedNodeId = -1;

			// Finding the z which is nearest to the neutral axis (zCent) at x = 0, to apply the UX constraint only there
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

				// Loaded flange nodes (x = snapped xL / xR, y = beam / 2, z = hWeb)
				bool onLoadLine = Math.Abs(node.Z - hWeb) < tolerance && Math.Abs(node.Y - beam / 2) < tolerance;
				if (onLoadLine && Math.Abs(node.X - xLmesh) < tolerance)
				{
					leftLoadedNodeId = id;
				}

				if (onLoadLine && Math.Abs(node.X - xRmesh) < tolerance)
				{
					rightLoadedNodeId = id;
				}
			}

			// No MPCs: each load is applied directly to a single flange node.
			// Negative sign: positive P means a downward load (-Z).
			var loads = new List<INodalLoadBoundaryCondition>
			{
				new NodalLoad(model.NodesDictionary[leftLoadedNodeId], StructuralDof.TranslationZ, amount: -pL),
				new NodalLoad(model.NodesDictionary[rightLoadedNodeId], StructuralDof.TranslationZ, amount: -pR)
			};

			model.BoundaryConditions.Add(new StructuralBoundaryConditionSet(constraints, loads));

			// Enable strain logging only on the elements around the two rosettes
			foreach (int id in leftRosetteElementIds.Concat(rightRosetteElementIds))
			{
				((Shell8NonLinear)model.ElementsDictionary[id]).logStrains = true;
			}

			SolveModel(model);

            // Feature vector in the same order as the paper: {exx_L, eyy_L, gxy_L, exx_R, eyy_R, gxy_R}
            var strainsL = ComputeRosetteStrains(model, leftRosetteElementIds, xLeftRosette, yLeftRosette);
            var strainsR = ComputeRosetteStrains(model, rightRosetteElementIds, xRightRosette, yRightRosette);
            return new double[] { strainsL[0], strainsL[1], strainsL[2], strainsR[0], strainsR[1], strainsR[2] };
        }

		private void SolveModel(Model model)
		{
            var watch = new Stopwatch();
			watch.Start();

            var solverFactory = new SuiteSparseSolver.Factory()
            {
                // No element-to-DOF map cache: a new Model (new element objects) is created at every call while the
                // algebraic model is reused, so a cache keyed by element reference would keep every old model in memory.
                DofOrderer = new DofOrderer(new NodeMajorDofOrderingStrategy(), new NodeMajorReordering(),
                    cacheElementToSubdomainDofMaps: false)
            };
            var algebraicModel = solverFactory.BuildAlgebraicModel(model);
			var solver = solverFactory.BuildSolver(algebraicModel);
			var problem = new ProblemStructural(model, algebraicModel);

			var loadControlAnalyzer = new LoadControlAnalyzer.Builder(algebraicModel, solver, problem, numIncrements: 1)
			{
				ResidualTolerance = 1E-3,			// not used when earlyStopIteration > 0
                MaxIterationsPerIncrement = 100,	// not used when earlyStopIteration > 0
                NumIterationsForMatrixRebuild = 1,   // not used when earlyStopIteration > 0
                earlyStopIteration = 1				// linear solution; read lastConvergedSmallStrains
            }.Build();
			var staticAnalyzer = new StaticAnalyzer(algebraicModel, problem, loadControlAnalyzer);
			if (reusableSolver == null)
			{
				reusableModel = model;
				reusableAlgebraicModel = algebraicModel;
				reusableSolver = solver;
                staticAnalyzer.Initialize();
			}
			else
			{
				model.ConnectDataStructures();
                //foreach (var element in model.EnumerateElements(0).Where(x => x is IStructuralElementType).Select(x => x as IStructuralElementType))
                //{
                //	element.StiffnessMatrix();
                //}
                var method = typeof(Shell8NonLinear).GetMethod("CalculateInitialConfigurationData", BindingFlags.NonPublic | BindingFlags.Instance);
                double[][] tx_i = null;
                object[] args = new object[] { tx_i };
                foreach (var element in model.EnumerateElements(0).Where(x => x is Shell8NonLinear).Select(x => x as Shell8NonLinear))
                {
                    method.Invoke(element, args);
                }

                reusableSolver.LinearSystem.RhsVector.Clear();
                var modelType = typeof(GlobalAlgebraicModel<SymmetricCscMatrix>).GetField("model", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);
                var algebraicModelTypeOfProblem = typeof(ProblemStructural).GetField("algebraicModel", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);
                var algebraicModelTypeOfParentAnalyzer = typeof(StaticAnalyzer).GetField("algebraicModel", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);
                var algebraicModelType = typeof(LoadControlAnalyzer).GetField("algebraicModel", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);
                var solverType = typeof(LoadControlAnalyzer).GetField("solver", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);
				modelType.SetValue(reusableAlgebraicModel, model);
                algebraicModelTypeOfProblem.SetValue(problem, reusableAlgebraicModel);
                algebraicModelTypeOfParentAnalyzer.SetValue(staticAnalyzer, reusableAlgebraicModel);
                algebraicModelType.SetValue(loadControlAnalyzer, reusableAlgebraicModel);
                solverType.SetValue(loadControlAnalyzer, reusableSolver);
                loadControlAnalyzer.Initialize(true);
            }

            staticAnalyzer.Solve();
            Debug.WriteLine($"Elapsed time: {watch.ElapsedMilliseconds}. RHS Norm: {loadControlAnalyzer.CurrentAnalysisLinearSystemRhs.Norm2()}");
            //reusableSolver = null;

            watch.Stop();
        }

        // Strains {exx, eyy, gxy} in microstrain at a rosette that coincides with a corner node shared by the 4 given
        // flange elements, on the outer surface (zeta = +1). For each element, the 4 mid-layer (zeta = 0) and the 4 top-layer
        // (zeta = +c) Gauss points are extrapolated in-plane to the node. The 4 element values are averaged in each layer
        // (nodal averaging), and the averages are then extrapolated linearly through the thickness to zeta = +1:
        // e(1) = e(0) + [e(c) - e(0)] / c.
        // Strain vector per Gauss point: [E11, E22, E33, 2E12, 2E23, 2E31] in global Cartesian axes (index 3 = gxy).
        // NOTE: ExtrapolationGaussLegendre2x2 assumes the Gauss point order of GaussLegendre2D 2x2 (Xi fastest, then Eta).
        //       Each zeta layer of GaussLegendre3D(2, 2, 3) (indices 4-7 and 8-11) has the same order.
        private static double[] ComputeRosetteStrains(Model model, int[] elementIds, double x, double y)
		{
			const double toMicrostrain = 1e6;
			double c = Math.Sqrt(3.0 / 5.0);
			var extrapolation = ExtrapolationGaussLegendre2x2.UniqueInstance;
			var midAverage = new double[3];
			var topAverage = new double[3];
			foreach (int elementId in elementIds)
			{
				var element = (Shell8NonLinear)model.ElementsDictionary[elementId];
				// Keep {exx, eyy, gxy} of each Gauss point
				double[][] strains = element.lastConvergedSmallStrains.Select(s => new[] { s[0], s[1], s[3] }).ToArray();

				// Natural coordinates of the rosette node within the element
				int localNode = -1;
				for (int i = 0; i < 4; i++)
				{
					if (Math.Abs(element.Nodes[i].X - x) < 1e-6 && Math.Abs(element.Nodes[i].Y - y) < 1e-6)
					{
						if (localNode != -1)
						{
							throw new InvalidOperationException($"More than one corner node of element {element.ID} at ({x}, {y}).");
						}
						localNode = i;
					}
				}

				if (localNode == -1)
				{
					throw new InvalidOperationException($"No corner node of element {element.ID} at ({x}, {y}).");
				}
				var nodeNatural = element.Interpolation.NodalNaturalCoordinates[localNode];

				double[] mid = extrapolation.ExtrapolateTensorFromGaussPoints(strains.Skip(4).Take(4).ToArray(), nodeNatural);
				double[] top = extrapolation.ExtrapolateTensorFromGaussPoints(strains.Skip(8).Take(4).ToArray(), nodeNatural);
				for (int k = 0; k < 3; k++)
				{
					midAverage[k] += mid[k] / elementIds.Length;
					topAverage[k] += top[k] / elementIds.Length;
				}
			}

			// Linear extrapolation through the thickness to zeta = +1, converted to microstrain
			var rosetteStrains = new double[3];
			for (int k = 0; k < 3; k++)
			{
				rosetteStrains[k] = toMicrostrain * (midAverage[k] + (topAverage[k] - midAverage[k]) / c);
			}

			return rosetteStrains;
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

				nodeData[i, 0] = double.Parse(parts[2], CultureInfo.InvariantCulture);
				nodeData[i, 1] = double.Parse(parts[3], CultureInfo.InvariantCulture);
				nodeData[i, 2] = double.Parse(parts[4], CultureInfo.InvariantCulture);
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
				var shell8Nodes = new int[9];
				shell8Nodes[0] = elementID;
				for (int i = 0; i < 8; i++)
				{
					shell8Nodes[i + 1] = (int)double.Parse(parts[i + 2], CultureInfo.InvariantCulture);
				}

				// Read normals from the last 3 columns
				double nx = double.Parse(parts[10], CultureInfo.InvariantCulture);
				double ny = double.Parse(parts[11], CultureInfo.InvariantCulture);
				double nz = double.Parse(parts[12], CultureInfo.InvariantCulture);

				shell8List.Add(shell8Nodes);
				shell8Normals.Add(new double[] { nx, ny, nz });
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
