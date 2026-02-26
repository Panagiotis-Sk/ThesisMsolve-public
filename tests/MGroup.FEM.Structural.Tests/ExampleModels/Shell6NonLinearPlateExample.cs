//using System.Collections.Generic;
//using MGroup.MSolve.Discretization.Entities;
//using MGroup.MSolve.Numerics.Integration.Quadratures;
//using MGroup.Constitutive.Structural.BoundaryConditions;
//using MGroup.FEM.Structural.Shells;
//using MGroup.Constitutive.Structural;
//using MGroup.Constitutive.Structural.Shells;

//namespace MGroup.FEM.Structural.Tests.ExampleModels
//{
//	public class Shell6NonLinearPlateExample
//	{
//		private static double[,] nodeData;

//        private static int[,] shell8Data;
//        private static int[,] shell6Data;
    
//		public static Model CreateModel()
//		{
//			var model = new Model();

//			model.SubdomainsDictionary.Add(key: 0, new Subdomain(id: 0));
//            string nodePath = @"C:\Users\User_1\Desktop\MSolve\shell6plate_files\dp0\SYS-1\MECH\N_AR_1.csv";
//			string elementPath = @"C:\Users\User_1\Desktop\MSolve\shell6plate_files\dp0\SYS-1\MECH\E_AR_1.csv";
			
//			nodeData = NodeDataImporter.ReadNodeDataFromCSV(nodePath);
//            (int[,] shell8Data, double[][] shell8Normals)
//                = ElementDataImporter.ReadShell8AndShell6FromCSV(elementPath);

//            for (var i = 0; i < nodeData.GetLength(0); i++)
//			{
//				model.NodesDictionary.Add(i + 1, new Node(id: i + 1, x: nodeData[i, 0], y: nodeData[i, 1], z: nodeData[i, 2]));
//			}

//			var tk_shell_plate = 500;
//			for (var i = 0; i < shell6Data.GetLength(0); i++)
//			{
//				var element = new Shell6NonLinear(
//					new[]
//					{
//						model.NodesDictionary[shell6Data[i, 0 + 1]],
//						model.NodesDictionary[shell6Data[i, 1 + 1]],
//						model.NodesDictionary[shell6Data[i, 2 + 1]],
//						model.NodesDictionary[shell6Data[i, 3 + 1]],
//						model.NodesDictionary[shell6Data[i, 4 + 1]],
//						model.NodesDictionary[shell6Data[i, 5 + 1]],
//					},
//					new ShellElasticMaterial3D(youngModulus: 135.3d, poissonRation: 0.3, shearCorrectionCoefficientK: 5 / 6d),
//                    TriangularPrism3D.GetQuadratureWithOrder(inPlaneOrder: 2, orderZeta: 2)
//                )
//				{
//					ID = i + 1,
//					oVn_i = new double[][] {
//						new double[] { 0,0,1 },
//						new double[] { 0,0,1 },
//						new double[] { 0,0,1 },
//						new double[] { 0,0,1 },
//						new double[] { 0,0,1 },
//						new double[] { 0,0,1 },
//					},
//					tk = new double[] {
//						tk_shell_plate,
//						tk_shell_plate,
//						tk_shell_plate,
//						tk_shell_plate,
//						tk_shell_plate,
//						tk_shell_plate,
//					}
//				};

//				model.ElementsDictionary.Add(element.ID, element);
//				model.SubdomainsDictionary[0].Elements.Add(element);
//			}

//			var cnstrnd = new int[] { 1, 9, 3, 11, 2, 12, 5, 15, 4, 16, 7, 19, 6, 20, 8, 10};
//			var constraints = new List<INodalDisplacementBoundaryCondition>();
//			for (var i = 0; i < cnstrnd.GetLength(0); i++)
//			{
//				constraints.Add(new NodalDisplacement(model.NodesDictionary[cnstrnd[i]], StructuralDof.TranslationX, amount: 0d));
//				constraints.Add(new NodalDisplacement(model.NodesDictionary[cnstrnd[i]], StructuralDof.TranslationY, amount: 0d));
//				constraints.Add(new NodalDisplacement(model.NodesDictionary[cnstrnd[i]], StructuralDof.TranslationZ, amount: 0d));
//				constraints.Add(new NodalDisplacement(model.NodesDictionary[cnstrnd[i]], StructuralDof.RotationX, amount: 0d));
//				constraints.Add(new NodalDisplacement(model.NodesDictionary[cnstrnd[i]], StructuralDof.RotationY, amount: 0d));
//			}

//			model.BoundaryConditions.Add(new StructuralBoundaryConditionSet(
//				constraints,
//				new[]
//				{
//					new NodalLoad(model.NodesDictionary[18],    StructuralDof.TranslationZ, amount: 1000 * 1d)
//				}
//			));

//			return model;
//		}

//		//public static IReadOnlyList<double[]> GetExpectedDisplacements()
//		//{
//		//	var expectedDisplacements = new double[4][];

//		//	// MIKRH AKRIVEIA TWN GAUSS POINT
//		//	//expectedDisplacements[0] = new Dictionary<int, double> {
//		//	//{ 0,1.341690670391555900e-21 }, {11,5.426715620119622300e-22 }, {23,3.510351163876216100e-19 }, {35,6.417697126233693400e-23 }, {47,9.703818759449350300e-06 }};
//		//	//expectedDisplacements[1] = new Dictionary<int, double> {
//		//	//{ 0,-1.766631410417230800e-10 }, {11,-1.766623168621910600e-10 }, {23,-1.384381502841035000e-16 }, {35,6.203787968704410500e-17 }, {47,9.703818433005175000e-06 }};
//		//	//expectedDisplacements[2] = new Dictionary<int, double> {
//		//	//{ 0,-5.299892610611580200e-10 }, {11,-5.299884368826366100e-10 }, {23,-1.389870365102331700e-16 }, {35,6.203729982771704200e-17 }, {47,1.940763607980495300e-05 }};
//		//	//expectedDisplacements[3] = new Dictionary<int, double> {
//		//	//{ 0,-7.066521335188173400e-10 }, {11,-7.066513887514916600e-10 }, {23,6.902764393184828500e-16 }, {35,-6.400975456584840300e-20 }, {47,1.940763490956924100e-05 }};

//		//	// MEGALH AKRIVEIA TWN GAUSS POINT
//		//	expectedDisplacements[0] = new double[] {
//		//		-2.609907246226515400e-22, 1.413528855321975800e-22, -2.458757134937532800e-19, 2.289334051771179900e-22, 9.703818759449467200e-06 };
//		//	expectedDisplacements[1] = new double[] {
//		//		-1.766635527587974300e-10, -1.766634689918627600e-10, 9.157257237104792300e-17, -2.559311444145733000e-16, 9.703818432907000400e-06 };
//		//	expectedDisplacements[2] = new double[] {
//		//		-5.299896727797873100e-10, -5.299895890111070100e-10, 9.124758457251682500e-17, -2.559323845353319000e-16, 1.940763607970688300e-05 };
//		//	expectedDisplacements[3] = new double[] {
//		//		-7.066535263910381200e-10, -7.066531664241640700e-10, 4.128219398586412200e-16, 2.340064775305142000e-18, 1.940763490936303600e-05 };

//		//	return expectedDisplacements;
//		//}
//	}
//}
