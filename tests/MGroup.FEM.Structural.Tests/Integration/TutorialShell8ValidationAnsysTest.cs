using System.Collections.Generic;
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
using Xunit;
using MGroup.FEM.Structural.Tests.Commons;

namespace MGroup.FEM.Structural.Tests.Integration
{
	public static class TutorialShell8ValidationAnsysTest
	{
		[Fact]
		private static void RunTest()
		{
			var model = TutorialShell8ValidationAnsysExample.CreateModel();
			SolveModel(model);
			//Assert.True(Utilities.AreDisplacementsSame(Shell8NonLinearPlateExample.GetExpectedDisplacements(), computedDisplacements, tolerance: 1E-11));
		}

		private static void SolveModel(Model model)
		{
			var solverFactory = new SkylineSolver.Factory();
			var algebraicModel = solverFactory.BuildAlgebraicModel(model);
			var solver = solverFactory.BuildSolver(algebraicModel);
			var problem = new ProblemStructural(model, algebraicModel);

            var linearnalyzer = new LinearAnalyzer(algebraicModel, solver, problem);
            var staticAnalyzer = new StaticAnalyzer(algebraicModel, problem, linearnalyzer);            

            var watchDofs = new List<(INode node, IDofType dof)>
			{
				(model.NodesDictionary[19], StructuralDof.TranslationX),
				(model.NodesDictionary[19], StructuralDof.TranslationY),
                (model.NodesDictionary[19], StructuralDof.TranslationZ)
				//(model.NodesDictionary[2], StructuralDof.TranslationX)				
			};

            linearnalyzer.LogFactory = new LinearAnalyzerLogFactory(watchDofs, algebraicModel);

            staticAnalyzer.Initialize();
			staticAnalyzer.Solve();

			var log = (DOFSLog)linearnalyzer.Logs[0];
			var vector = solver.LinearSystem.Solution.SingleVector;


        }
	}
}
