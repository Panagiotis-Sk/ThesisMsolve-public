using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using MGroup.MSolve.Discretization.Entities;
using MGroup.MSolve.DataStructures;
using MGroup.MSolve.Numerics.Integration.Quadratures;
using MGroup.Constitutive.Structural.BoundaryConditions;
using MGroup.MSolve.Discretization.Dofs;
using MGroup.FEM.Structural.Shells;
using MGroup.Constitutive.Structural;
using MGroup.Constitutive.Structural.Shells;
using MGroup.MSolve.Solution;
using MGroup.NumericalAnalyzers;
using MGroup.NumericalAnalyzers.Logging;
using MGroup.Solvers.Direct;
using MGroup.NumericalAnalyzers.Discretization.NonLinear;
using MGroup.FEM.Structural.Tests.ExampleModels;
using MGroup.FEM.Structural.Tests.Output; // Needed for VtkFileWriter2
using MGroup.Solvers.AlgebraicModel;      // Needed for GlobalAlgebraicModel
using MGroup.LinearAlgebra.Matrices;
using MGroup.LinearAlgebra.Vectors;
using MGroup.MSolve.Solution.LinearSystem;
using Xunit;
using MGroup.FEM.Structural.Tests.Commons;

namespace MGroup.FEM.Structural.Tests.Integration
{
	public static class Shell8CChannelBeamHealthyTest
    {
		[Fact]
		private static void RunTest()
		{
            var (model, validNodes) = Shell8CChannelBeamHealthyExample.CreateModel();
            SolveModel(model, validNodes);
            //Assert.True(Utilities.AreDisplacementsSame(Shell8NonLinearPlateExample.GetExpectedDisplacements(), computedDisplacements, tolerance: 1E-11));
        }

		private static void SolveModel(Model model, List<int> validNodes)
		{
			var solverFactory = new SkylineSolver.Factory();
			var algebraicModel = solverFactory.BuildAlgebraicModel(model);
			var solver = solverFactory.BuildSolver(algebraicModel);
			var problem = new ProblemStructural(model, algebraicModel);

            var linearnalyzer = new LinearAnalyzer(algebraicModel, solver, problem);
            var staticAnalyzer = new StaticAnalyzer(algebraicModel, problem, linearnalyzer);            

            var watchDofs = new List<(INode node, IDofType dof)>
			{
				(model.NodesDictionary[9672], StructuralDof.TranslationX),
				(model.NodesDictionary[9672], StructuralDof.TranslationY),
                (model.NodesDictionary[9672], StructuralDof.TranslationZ),
            };

            linearnalyzer.LogFactory = new LinearAnalyzerLogFactory(watchDofs, algebraicModel);

            staticAnalyzer.Initialize();
			staticAnalyzer.Solve();

			var log = (DOFSLog)linearnalyzer.Logs[0];
			var vector = solver.LinearSystem.Solution;

            // --- EXPORT TO PARAVIEW (VTK) ---
            string outDir = @"D:\ANSYS_WORKING_DIRECTORY";
            Directory.CreateDirectory(outDir);
            string vtkPath = Path.Combine(outDir, "CChannelBeamHealthy_LinearResults.vtk");

            ExportLinearResultsToVtk(vtkPath, model, algebraicModel, vector, validNodes);

        }
        private static void ExportLinearResultsToVtk(
            string path,
            Model model,
            GlobalAlgebraicModel<SkylineMatrix> algebraicModel,
            IGlobalVector solutionVector, List<int> validNodes)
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
