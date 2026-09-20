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
			var (model, validNodes) = Shell8CChannelBeamHealthyExample.CreateModel();
			var computedDisplacements = SolveModel(model, validNodes);
            //Assert.True(Utilities.AreDisplacementsSame(Shell8CChannelBeamHealthySimpleExample.GetExpectedDisplacements(), computedDisplacements, tolerance: 1E-11));
        }

		private static IncrementalDisplacementsLog SolveModel(Model model, List<int> validNodes)
        {
			var elementForStrainLogging = (Shell8NonLinear)model.ElementsDictionary[1];
            var ips = elementForStrainLogging.QuadratureForStiffness.IntegrationPoints;
            elementForStrainLogging.logStrains = true;

            var solverFactory = new SuiteSparseSolver.Factory() { DofOrderer = new DofOrderer(new NodeMajorDofOrderingStrategy(), new NodeMajorReordering()) };
            var algebraicModel = solverFactory.BuildAlgebraicModel(model);
            var solver = solverFactory.BuildSolver(algebraicModel);
            var problem = new ProblemStructural(model, algebraicModel);

			var loadControlAnalyzerBuilder = new LoadControlAnalyzer.Builder(algebraicModel, solver, problem, numIncrements: 1);
			loadControlAnalyzerBuilder.ResidualTolerance = 1E-3;
			loadControlAnalyzerBuilder.MaxIterationsPerIncrement = 100;
			loadControlAnalyzerBuilder.NumIterationsForMatrixRebuild = 10;
            loadControlAnalyzerBuilder.earlyStopIteration = 1;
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

            string outDir = @"D:\ANSYS_WORKING_DIRECTORY";
            Directory.CreateDirectory(outDir);
            string vtkPath = Path.Combine(outDir, "CChannelBeamHealthy_NonLinearResults.vtk");

            ExportLinearResultsToVtk(vtkPath, model, algebraicModel, vector, validNodes);

            var strains = elementForStrainLogging.lastConvergedStrains;
			Assert.NotNull(strains);

            //// 1. Find GP at the BOTTOM surface (minimum Zeta) 
            //// and closest to the center (Xi ~ 0, Eta ~ 0)
            //int bottomGpIndex = ips.Select((gp, index) => new { gp, index })
            //                       .OrderBy(x => x.gp.Zeta)              // Ascending order (bottom surface)
            //                       .ThenBy(x => Math.Abs(x.gp.Xi))       // Closest to 0 (center)
            //                       .ThenBy(x => Math.Abs(x.gp.Eta))
            //                       .First().index;

            //// 2. Find GP at the MID surface (Zeta closest to 0)
            //int midGpIndex = ips.Select((gp, index) => new { gp, index })
            //                    .OrderBy(x => Math.Abs(x.gp.Zeta))       // Zeta closest to 0
            //                    .First().index;

            //// 3. Find GP at the TOP surface (maximum Zeta)
            //int topGpIndex = ips.Select((gp, index) => new { gp, index })
            //                    .OrderByDescending(x => x.gp.Zeta)       // Descending order (top surface)
            //                    .First().index;

            //// Store the strains of the top surface for the current increment
            //double[] topStrains = (double[])elementForStrainLogging.lastConvergedStrains[topGpIndex].Clone();

            //// Alternatively, select the Gauss point by proximity to a node instead of by natural coordinates.
            //var nearestToNode = Shell8StrainLocator.GetStrainsAtNearestGaussPoint(model, nodeId: 7);
            //Assert.NotNull(nearestToNode.Strains);

            //// Same node, but restricted to the top surface of the shell.
            //var nearestToNodeAtTop = Shell8StrainLocator.GetStrainsAtNearestGaussPoint(
            //    model, nodeId: 7, preferredZeta: 1d);
            //Assert.NotNull(nearestToNodeAtTop.Strains);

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
