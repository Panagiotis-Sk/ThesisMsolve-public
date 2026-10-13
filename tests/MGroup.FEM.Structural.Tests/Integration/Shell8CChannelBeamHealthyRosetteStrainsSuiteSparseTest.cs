using MGroup.Constitutive.Structural;
using MGroup.Constitutive.Structural.BoundaryConditions;
using MGroup.Constitutive.Structural.Shells;
using MGroup.FEM.Structural.Shells;
using MGroup.FEM.Structural.Tests.Commons;
using MGroup.FEM.Structural.Tests.ExampleModels;
using MGroup.FEM.Structural.Tests.Output;
using MGroup.LinearAlgebra.Matrices;
using MGroup.MSolve.DataStructures;
using MGroup.MSolve.Discretization.Dofs;
using MGroup.MSolve.Discretization.Entities;
using MGroup.MSolve.Numerics.Integration.Quadratures;
using MGroup.MSolve.Numerics.Interpolation.GaussPointExtrapolation;
using MGroup.MSolve.Solution;
using MGroup.MSolve.Solution.LinearSystem;
using MGroup.NumericalAnalyzers;
using MGroup.NumericalAnalyzers.Discretization.NonLinear;
using MGroup.NumericalAnalyzers.Logging;
using MGroup.Solvers.AlgebraicModel;
using MGroup.Solvers.Direct;
using MGroup.Solvers.DofOrdering;
using MGroup.Solvers.DofOrdering.Reordering;
using MGroup.Solvers.Iterative;
using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;
using System.IO;

namespace MGroup.FEM.Structural.Tests.Integration
{
	public static class Shell8CChannelBeamHealthyRosetteStrainsSuiteSparseTest
    {
		[Fact]
		private static void RunTest()
		{
			var (model, validNodes) = Shell8CChannelBeamHealthyTwoLoadsExample.CreateModel();
			var computedDisplacements = SolveModel(model, validNodes);
            //Assert.True(Utilities.AreDisplacementsSame(Shell8CChannelBeamHealthySimpleExample.GetExpectedDisplacements(), computedDisplacements, tolerance: 1E-11));
        }

		private static IncrementalDisplacementsLog SolveModel(Model model, List<int> validNodes)
        {
			// Gauss point index in lastConvergedStrains for GaussLegendre3D(2, 2, 3): Xi fastest, then Eta, then Zeta
			// (index = 4*iZeta + 2*iEta + iXi). a = 1/sqrt(3) = 0.5774, c = sqrt(3/5) = 0.7746.
			// Nearest corner node = local index in element.Nodes: 0 (+1,+1), 1 (-1,+1), 2 (-1,-1), 3 (+1,-1).
			//  Index |  Xi  |  Eta |  Zeta | Layer  | Quadrant (Xi, Eta)       | Nearest corner node
			//  ------+------+------+-------+--------+--------------------------+--------------------
			//    0   |  -a  |  -a  |  -c   | bottom | bottom-left  (ξ<0, η<0)  | 2
			//    1   |  +a  |  -a  |  -c   | bottom | bottom-right (ξ>0, η<0)  | 3
			//    2   |  -a  |  +a  |  -c   | bottom | top-left     (ξ<0, η>0)  | 1
			//    3   |  +a  |  +a  |  -c   | bottom | top-right    (ξ>0, η>0)  | 0
			//    4   |  -a  |  -a  |   0   | middle | bottom-left  (ξ<0, η<0)  | 2
			//    5   |  +a  |  -a  |   0   | middle | bottom-right (ξ>0, η<0)  | 3
			//    6   |  -a  |  +a  |   0   | middle | top-left     (ξ<0, η>0)  | 1
			//    7   |  +a  |  +a  |   0   | middle | top-right    (ξ>0, η>0)  | 0
			//    8   |  -a  |  -a  |  +c   | top    | bottom-left  (ξ<0, η<0)  | 2
			//    9   |  +a  |  -a  |  +c   | top    | bottom-right (ξ>0, η<0)  | 3
			//   10   |  -a  |  +a  |  +c   | top    | top-left     (ξ<0, η>0)  | 1
			//   11   |  +a  |  +a  |  +c   | top    | top-right    (ξ>0, η>0)  | 0

			// Elements around the rosettes (4 flange elements sharing the rosette node)
			//int[] leftElementIds = { 56, 108, 42, 105 };        // left rosette (x = 269, y = 11.9)
			//int[] rightElementIds = { 113, 164, 110, 153 };   // right rosette (x = 320, y = 23.9)
			//int[] leftElementIds = { 135, 295, 108, 289 };        // left rosette (x = 269, y = 11.9)
			//int[] rightElementIds = { 312, 463, 306, 441 };   // right rosette (x = 320, y = 23.9)
			int[] leftElementIds = { 432, 996, 378, 985 };        // left rosette (x = 269, y = 11.9)
			int[] rightElementIds = { 1039, 1546, 1028, 1502 };   // right rosette (x = 320, y = 23.9)
			foreach (int id in leftElementIds.Concat(rightElementIds))
			{
				((Shell8NonLinear)model.ElementsDictionary[id]).logStrains = true;
			}

            var solverFactory = new SuiteSparseSolver.Factory() { DofOrderer = new DofOrderer(new NodeMajorDofOrderingStrategy(), new NodeMajorReordering()) };
            var algebraicModel = solverFactory.BuildAlgebraicModel(model);
            var solver = solverFactory.BuildSolver(algebraicModel);
            var problem = new ProblemStructural(model, algebraicModel);

			var loadControlAnalyzerBuilder = new LoadControlAnalyzer.Builder(algebraicModel, solver, problem, numIncrements: 1);
            loadControlAnalyzerBuilder.ResidualTolerance = 1E-3;          // not used when earlyStopIteration > 0
            loadControlAnalyzerBuilder.MaxIterationsPerIncrement = 100;    // not used when earlyStopIteration > 0
            loadControlAnalyzerBuilder.NumIterationsForMatrixRebuild = 1;  // not used when earlyStopIteration > 0; full nonlinear analysis needs 1 to converge
            loadControlAnalyzerBuilder.earlyStopIteration = 1;             // linear solution; read lastConvergedSmallStrains
            var loadControlAnalyzer = loadControlAnalyzerBuilder.Build();
			var staticAnalyzer = new StaticAnalyzer(algebraicModel, problem, loadControlAnalyzer);

			var watchDofs = new List<(INode node, IDofType dof)>
			{
				(model.NodesDictionary[6168], StructuralDof.TranslationX),
				(model.NodesDictionary[6168], StructuralDof.TranslationY),
				(model.NodesDictionary[6168], StructuralDof.TranslationZ)
			};
			var log1 = new IncrementalDisplacementsLog(watchDofs, algebraicModel);
			loadControlAnalyzer.IncrementalDisplacementsLog = log1;

			staticAnalyzer.Initialize();
			staticAnalyzer.Solve();

            var vector = loadControlAnalyzer.CurrentAnalysisResult;

            string outDir = @"D:\ANSYS_WORKING_DIRECTORY";
            Directory.CreateDirectory(outDir);
            string vtkPath = Path.Combine(outDir, "CChannelBeamHealthy_NonLinearResults.vtk");

            ExportLinearResultsToVtk(vtkPath, model, algebraicModel, vector, validNodes);

			foreach (int id in leftElementIds.Concat(rightElementIds))
			{
				Assert.NotNull(((Shell8NonLinear)model.ElementsDictionary[id]).lastConvergedSmallStrains);
			}

			// Strains {exx, eyy, gxy} at the rosettes, on the outer surface of the flange (zeta = +1)
			double[] rosetteStrainsLeft = ComputeRosetteStrains(model, leftElementIds, x: 269, y: 11.9);
			double[] rosetteStrainsRight = ComputeRosetteStrains(model, rightElementIds, x: 320, y: 23.9);

            return log1;
		}

		// Strains {exx, eyy, gxy} at a rosette that coincides with a corner node shared by the 4 given flange elements,
		// on the outer surface (zeta = +1). For each element, the 4 mid-layer (zeta = 0) and the 4 top-layer (zeta = +c)
		// Gauss points are extrapolated in-plane to the node. The 4 element values are averaged in each layer
		// (nodal averaging), and the averages are then extrapolated linearly through the thickness to zeta = +1:
		// e(1) = e(0) + [e(c) - e(0)] / c.
		// NOTE: ExtrapolationGaussLegendre2x2 assumes the Gauss point order of GaussLegendre2D 2x2 (Xi fastest, then Eta).
		//       Each zeta layer of GaussLegendre3D(2, 2, 3) (indices 4-7 and 8-11) has the same order.
		private static double[] ComputeRosetteStrains(Model model, int[] elementIds, double x, double y)
		{
			double c = Math.Sqrt(3.0 / 5.0);
			var extrapolation = ExtrapolationGaussLegendre2x2.UniqueInstance;
			var midAverage = new double[3];
			var topAverage = new double[3];
			foreach (int elementId in elementIds)
			{
				var element = (Shell8NonLinear)model.ElementsDictionary[elementId];
				// lastConvergedStrains[gp] = [E11, E22, E33, 2E12, 2E23, 2E31]; keep {exx, eyy, gxy}.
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
			
			// Linear extrapolation through the thickness to zeta = +1: e(1) = e(0) + [e(c) - e(0)] / c
			var rosetteStrains = new double[3];
			for (int k = 0; k < 3; k++)
			{
				rosetteStrains[k] = midAverage[k] + (topAverage[k] - midAverage[k]) / c;
			}

			return rosetteStrains;
		}

        private static void ExportLinearResultsToVtk<TMatrix>(
            string path,
            Model model,
            GlobalAlgebraicModel<TMatrix> algebraicModel,
            IGlobalVector solutionVector, List<int> validNodes)
            where TMatrix : class, IMatrix
        {
            // Keeping only the elements that have 8 nodes (i.e., the Shell8 elements of your model)
            var filteredElements = model.ElementsDictionary
                .Where(kvp => kvp.Value.Nodes.Count == 8)
                .ToDictionary(kvp => kvp.Key, kvp => kvp.Value);

            //Filtering the Nodes, excluding the MPC nodes
            var filteredNodes = validNodes.ToDictionary(id => id, id => model.NodesDictionary[id]);

            using (var writer = new VtkFileWriter2(path, 3, CellType.Shell8))
            {

                writer.WriteMesh(filteredNodes, filteredElements);

                // Must follow the same order as the writer
                var nodeList = filteredNodes.Values.OrderBy(n => n.ID).ToList();

                // Extracting the results from the linear system vector
                var currentSolution = algebraicModel.ExtractAllResults(solutionVector);

                var displacements = new List<double[]>(nodeList.Count);
                foreach (var node in nodeList)
                {
                    // Using TryGetValue for safety.
                    // If a node does not have, for example, TranslationZ (due to boundary condition), it will simply get 0.0
                    currentSolution.Data.TryGetValue(node.ID, 0, out double ux);
                    currentSolution.Data.TryGetValue(node.ID, 1, out double uy);
                    currentSolution.Data.TryGetValue(node.ID, 2, out double uz);

                    displacements.Add(new double[] { ux, uy, uz });
                }

                // 3. Writing the displacements field to the VTK file
                writer.WriteVectorField("Displacements", displacements);
            }

            Console.WriteLine($"Vtk Results successfully written at {path}");
        }
    }
}
