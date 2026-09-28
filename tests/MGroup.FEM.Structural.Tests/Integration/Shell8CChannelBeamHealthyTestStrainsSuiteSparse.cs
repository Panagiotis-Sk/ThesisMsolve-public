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
	public static class Shell8CChannelBeamHealthyTestStrainsSuiteSparse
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
			var elementA = (Shell8NonLinear)model.ElementsDictionary[432];
			var elementB = (Shell8NonLinear)model.ElementsDictionary[996];
            var elementC = (Shell8NonLinear)model.ElementsDictionary[378];
            var elementD = (Shell8NonLinear)model.ElementsDictionary[985];
            elementA.logStrains = true;
			elementB.logStrains = true;
            elementC.logStrains = true;
            elementD.logStrains = true;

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
				(model.NodesDictionary[6941], StructuralDof.TranslationX),
				(model.NodesDictionary[6941], StructuralDof.TranslationY),
				(model.NodesDictionary[6941], StructuralDof.TranslationZ)
			};
			var log1 = new IncrementalDisplacementsLog(watchDofs, algebraicModel);
			loadControlAnalyzer.IncrementalDisplacementsLog = log1;

			staticAnalyzer.Initialize();
			staticAnalyzer.Solve();

            var vector = loadControlAnalyzer.CurrentAnalysisResult;

            //string outDir = @"D:\ANSYS_WORKING_DIRECTORY";
            //Directory.CreateDirectory(outDir);
            //string vtkPath = Path.Combine(outDir, "CChannelBeamHealthy_NonLinearResults.vtk");

            //ExportLinearResultsToVtk(vtkPath, model, algebraicModel, vector, validNodes);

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

            return log1;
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
