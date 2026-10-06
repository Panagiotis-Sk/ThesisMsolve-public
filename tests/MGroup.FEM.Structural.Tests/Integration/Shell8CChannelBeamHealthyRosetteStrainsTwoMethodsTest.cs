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
	public static class Shell8CChannelBeamHealthyRosetteStrainsTwoMethodsTest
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
			var elementA = (Shell8NonLinear)model.ElementsDictionary[1039];
			var elementB = (Shell8NonLinear)model.ElementsDictionary[1546];
            var elementC = (Shell8NonLinear)model.ElementsDictionary[1028];
            var elementD = (Shell8NonLinear)model.ElementsDictionary[1502];
            elementA.logStrains = true;
			elementB.logStrains = true;
            elementC.logStrains = true;
            elementD.logStrains = true;

			// Elements around the left rosette (x = 269, y = 11.9)
			int[] leftElementIds = { 432, 996, 378, 985 };
			foreach (int id in leftElementIds)
			{
				((Shell8NonLinear)model.ElementsDictionary[id]).logStrains = true;
			}

            var solverFactory = new SuiteSparseSolver.Factory() { DofOrderer = new DofOrderer(new NodeMajorDofOrderingStrategy(), new NodeMajorReordering()) };
            var algebraicModel = solverFactory.BuildAlgebraicModel(model);
            var solver = solverFactory.BuildSolver(algebraicModel);
            var problem = new ProblemStructural(model, algebraicModel);

			var loadControlAnalyzerBuilder = new LoadControlAnalyzer.Builder(algebraicModel, solver, problem, numIncrements: 1);
			loadControlAnalyzerBuilder.ResidualTolerance = 1E-3;
			loadControlAnalyzerBuilder.MaxIterationsPerIncrement = 100;
            loadControlAnalyzerBuilder.NumIterationsForMatrixRebuild = 1;
            //loadControlAnalyzerBuilder.earlyStopIteration = 1;
            var loadControlAnalyzer = loadControlAnalyzerBuilder.Build();
			var staticAnalyzer = new StaticAnalyzer(algebraicModel, problem, loadControlAnalyzer);

			var watchDofs = new List<(INode node, IDofType dof)>
			{
				(model.NodesDictionary[4496], StructuralDof.TranslationX),
				(model.NodesDictionary[4496], StructuralDof.TranslationY),
				(model.NodesDictionary[4496], StructuralDof.TranslationZ)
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

            Assert.NotNull(elementA.lastConvergedStrains);
			Assert.NotNull(elementB.lastConvergedStrains);
            Assert.NotNull(elementC.lastConvergedStrains);
            Assert.NotNull(elementD.lastConvergedStrains);

            // Strain vector per Gauss point: [E11, E22, E33, 2E12, 2E23, 2E31] (Green-Lagrange, global Cartesian axes).
            double[] strainsA = elementA.lastConvergedStrains[10];
			double epsilonXX_A = strainsA[0];
			double epsilonYY_A = strainsA[1];
			double gammaXY_A = strainsA[3];

			double[] strainsB = elementB.lastConvergedStrains[11];
			double epsilonXX_B = strainsB[0];
			double epsilonYY_B = strainsB[1];
			double gammaXY_B = strainsB[3];

            double[] strainsC = elementC.lastConvergedStrains[8];
            double epsilonXX_C = strainsC[0];
            double epsilonYY_C = strainsC[1];
            double gammaXY_C = strainsC[3];

            double[] strainsD = elementD.lastConvergedStrains[9];
            double epsilonXX_D = strainsD[0];
            double epsilonYY_D = strainsD[1];
            double gammaXY_D = strainsD[3];

			// Each result is {exx, eyy, gxy} at zeta = +1. Relative difference = (method2 - method1) / method1.
			int[] rightElementIds = { 1039, 1546, 1028, 1502 };
			var (method1Right, method2Right, method2PerElementRight, relativeDifferenceRight) =
				ComputeRosetteStrains(model, rightElementIds, x: 320, y: 23.9);
			var (method1Left, method2Left, method2PerElementLeft, relativeDifferenceLeft) =
				ComputeRosetteStrains(model, leftElementIds, x: 269, y: 11.9);

            return log1;
		}

		// Strains at a rosette that coincides with a corner node shared by the 4 given flange elements, at zeta = +1.
		// Method 1: per element, the top/mid Gauss points of the quadrant nearest the node are extrapolated linearly to
		//           zeta = +1, then the 4 resulting points are interpolated bilinearly to (x, y).
		// Method 2: per element, the 4 top and the 4 mid Gauss points are extrapolated in-plane to the node, then linearly
		//           to zeta = +1, and the 4 element values are averaged.
		private static (double[] method1, double[] method2, double[][] method2PerElement, double[] relativeDifference)
			ComputeRosetteStrains(Model model, int[] elementIds, double x, double y)
		{
			double c = Math.Sqrt(3.0 / 5.0);
			var points = new (double x, double y, double[] strains)[4];
			var method2PerElement = new double[4][];
			for (int e = 0; e < 4; e++)
			{
				var element = (Shell8NonLinear)model.ElementsDictionary[elementIds[e]];
				// lastConvergedStrains[gp] = [E11, E22, E33, 2E12, 2E23, 2E31]; keep {exx, eyy, gxy}.
				double[][] strains = element.lastConvergedStrains.Select(s => new[] { s[0], s[1], s[3] }).ToArray();

				int localNode = Enumerable.Range(0, 4).Single(
					i => Math.Abs(element.Nodes[i].X - x) < 1e-6 && Math.Abs(element.Nodes[i].Y - y) < 1e-6);
				var nodeNatural = element.Interpolation.NodalNaturalCoordinates[localNode];

				// Method 1: Gauss point index = 4*iZeta + 2*iEta + iXi (see table in SolveModel)
				int quadrant = 2 * (nodeNatural.Eta > 0 ? 1 : 0) + (nodeNatural.Xi > 0 ? 1 : 0);
				var gaussPointPosition = element.Interpolation.TransformNaturalToCartesian(
					element.Nodes, element.QuadratureForStiffness.IntegrationPoints[8 + quadrant]);
				var surfaceStrains = new double[3];
				for (int k = 0; k < 3; k++)
				{
					surfaceStrains[k] = strains[4 + quadrant][k] + (strains[8 + quadrant][k] - strains[4 + quadrant][k]) / c;
				}
				points[e] = (gaussPointPosition.X, gaussPointPosition.Y, surfaceStrains);

				// Method 2: layers are slices [4*iZeta .. 4*iZeta+3], in the same order as GaussLegendre2D 2x2
				var extrapolation = ExtrapolationGaussLegendre2x2.UniqueInstance;
				double[] mid = extrapolation.ExtrapolateTensorFromGaussPoints(strains.Skip(4).Take(4).ToArray(), nodeNatural);
				double[] top = extrapolation.ExtrapolateTensorFromGaussPoints(strains.Skip(8).Take(4).ToArray(), nodeNatural);
				method2PerElement[e] = new double[3];
				for (int k = 0; k < 3; k++)
				{
					method2PerElement[e][k] = mid[k] + (top[k] - mid[k]) / c;
				}
			}

			// Bilinear interpolation on the axis-aligned rectangle formed by the 4 points
			double lx = points.Max(p => p.x) - points.Min(p => p.x);
			double ly = points.Max(p => p.y) - points.Min(p => p.y);
			var method1 = new double[3];
			var method2 = new double[3];
			var relativeDifference = new double[3];
			for (int k = 0; k < 3; k++)
			{
				method1[k] = points.Sum(p => (1 - Math.Abs(x - p.x) / lx) * (1 - Math.Abs(y - p.y) / ly) * p.strains[k]);
				method2[k] = method2PerElement.Average(s => s[k]);
				relativeDifference[k] = (method2[k] - method1[k]) / method1[k];
			}

			return (method1, method2, method2PerElement, relativeDifference);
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
