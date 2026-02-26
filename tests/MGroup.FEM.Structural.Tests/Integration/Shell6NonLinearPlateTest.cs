//using System.Collections.Generic;
//using MGroup.MSolve.Discretization.Entities;
//using MGroup.MSolve.DataStructures;
//using MGroup.MSolve.Numerics.Integration.Quadratures;
//using MGroup.Constitutive.Structural.BoundaryConditions;
//using MGroup.MSolve.Discretization.Dofs;
//using MGroup.FEM.Structural.Shells;
//using MGroup.Constitutive.Structural;
//using MGroup.Constitutive.Structural.Shells;
//using MGroup.MSolve.Solution;
//using MGroup.NumericalAnalyzers;
//using MGroup.NumericalAnalyzers.Logging;
//using MGroup.Solvers.Direct;
//using MGroup.NumericalAnalyzers.Discretization.NonLinear;
//using MGroup.FEM.Structural.Tests.ExampleModels;
//using Xunit;
//using MGroup.FEM.Structural.Tests.Commons;
//using System;

//namespace MGroup.FEM.Structural.Tests.Integration
//{
//	public static class Shell6NonLinearPlateTest
//	{
//        private static List<(INode node, IDofType dof)> watchDofs = new List<(INode node, IDofType dof)>();
//        [Fact]
//		private static void RunTest()
//		{
//            var model = Shell6NonLinearPlateExample.CreateModel();
//            var log = SolveModel(model);
//            //try
//            //{
//            //    var model = Shell6NonLinearPlateExample.CreateModel();

//            //    if (model == null)
//            //    {
//            //        Console.WriteLine("Model is null — likely due to an internal error in CreateModel.");
//            //        Assert.False(true, "Model returned was null.");
//            //    }
//            //    else
//            //    {
//            //        var log = SolveModel(model);
//            //    }
//            //}
//            //catch (Exception ex)
//            //{
//            //    Console.WriteLine($"EXCEPTION in CreateModel: {ex.Message}");
//            //    Console.WriteLine($"STACK TRACE:\n{ex.StackTrace}");
//            //    throw; // Optional: rethrow for test failure
//            //}
//            //Assert.True(Utilities.AreDisplacementsSame(Shell6NonLinearPlateExample.GetExpectedDisplacements(), computedDisplacements, tolerance: 1E-11));
//        }


//        private static DOFSLog SolveModel(Model model)
//        {
//            //var pcgFactory = new PcgAlgorithm.Factory
//            //{
//            //    ResidualTolerance = 1E-6,
//            //    MaxIterationsProvider = new PercentageMaxIterationsProvider(maxIterationsOverMatrixOrder: 0.5)
//            //};

//            var solverFactory = new SkylineSolver.Factory();
//            var algebraicModel = solverFactory.BuildAlgebraicModel(model);
//            var solver = solverFactory.BuildSolver(algebraicModel);
//            var problem = new ProblemStructural(model, algebraicModel);
//            //var solverFactory = new PcgSolver.Factory();
//            //solverFactory.PcgAlgorithm = pcgFactory.Build();
//            //var algebraicModel = solverFactory.BuildAlgebraicModel(model);
//            //var solver = solverFactory.BuildSolver(algebraicModel);
//            //var problem = new ProblemStructural(model, algebraicModel);

//            var linearnalyzer = new LinearAnalyzer(algebraicModel, solver, problem);
//            var staticAnalyzer = new StaticAnalyzer(algebraicModel, problem, linearnalyzer);


//            //         var watchDofs = new List<(INode node, IDofType dof)>
//            //{
//            //	(model.NodesDictionary[4], StructuralDof.TranslationZ),
//            //	(model.NodesDictionary[4], StructuralDof.TranslationY),
//            //	(model.NodesDictionary[3], StructuralDof.TranslationZ),
//            //	(model.NodesDictionary[5], StructuralDof.TranslationX),
//            //	(model.NodesDictionary[5], StructuralDof.TranslationZ)
//            //};
//            var watchDofs = new List<(INode node, IDofType dof)>();

//            watchDofs.Add((model.NodesDictionary[18], StructuralDof.TranslationZ));
//            watchDofs.Add((model.NodesDictionary[14], StructuralDof.TranslationY));
//            watchDofs.Add((model.NodesDictionary[14], StructuralDof.TranslationZ));
//            watchDofs.Add((model.NodesDictionary[14], StructuralDof.TranslationX));
//            watchDofs.Add((model.NodesDictionary[17], StructuralDof.TranslationZ));
//            watchDofs.Add((model.NodesDictionary[21], StructuralDof.TranslationZ));

//            linearnalyzer.LogFactory = new LinearAnalyzerLogFactory(watchDofs, algebraicModel);

//            staticAnalyzer.Initialize();
//            staticAnalyzer.Solve(); https://pkgs.dev.azure.com/mgroupntua/MSolve/_packaging/MGroup/nuget/v3/index.json

//            var Node18dispZ = ((DOFSLog)linearnalyzer.Logs[0]).DOFValues[model.NodesDictionary[18], StructuralDof.TranslationZ];
//            // var Node4dispY = ((DOFSLog)linearnalyzer.Logs[0]).DOFValues[model.NodesDictionary[4], StructuralDof.TranslationY];
//            var Node14dispZ = ((DOFSLog)linearnalyzer.Logs[0]).DOFValues[model.NodesDictionary[14], StructuralDof.TranslationZ];
//            var Node14dispX = ((DOFSLog)linearnalyzer.Logs[0]).DOFValues[model.NodesDictionary[14], StructuralDof.TranslationX];
//            var Node17dispZ = ((DOFSLog)linearnalyzer.Logs[0]).DOFValues[model.NodesDictionary[17], StructuralDof.TranslationZ];
//            var Node21dispZ = ((DOFSLog)linearnalyzer.Logs[0]).DOFValues[model.NodesDictionary[21], StructuralDof.TranslationZ];


//            return (DOFSLog)linearnalyzer.Logs[0];

//        }
//    }
//}

