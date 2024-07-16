using System;
using System.Collections.Generic;
using System.Text;
using System.Collections.Generic;
using MGroup.Constitutive.Structural;
using MGroup.MSolve.Numerics.Interpolation;
using MGroup.MSolve.Numerics.Interpolation.Jacobians;
using MGroup.LinearAlgebra.Matrices;
using MGroup.MSolve.Discretization;
using MGroup.MSolve.Discretization.Dofs;
using MGroup.MSolve.Discretization.Entities;
using MGroup.MSolve.Discretization.BoundaryConditions;
using MGroup.MSolve.Numerics.Integration.Quadratures;
using MGroup.Constitutive.Structural.Shells;
using MGroup.FEM.Structural.Helpers;
using MGroup.MSolve.DataStructures;
using MGroup.MSolve.Constitutive;
using System.Linq;
using MGroup.Constitutive.Structural.Continuum;

namespace ISAAR.MSolve.FEM.Elements
{
	public class MohrTri6 : IStructuralElementType
	{
		private static readonly IDofType[] nodalDOFTypes = new IDofType[5] { StructuralDof.TranslationX, StructuralDof.TranslationY, StructuralDof.TranslationZ, StructuralDof.RotationX, StructuralDof.RotationY };
		private static readonly IDofType[][] dofTypes = new IDofType[][] { nodalDOFTypes, nodalDOFTypes, nodalDOFTypes, nodalDOFTypes, nodalDOFTypes, nodalDOFTypes };
		protected IElementDofEnumerator dofEnumerator = new GenericDofEnumerator();
		// private DynamicMaterial dynamicProperties;
		private readonly IList<ElasticMaterial3D> materialsAtGaussPoints;
		private readonly TriangleQuadratureSymmetricGaussian integration;

		private double YoungsModulus;
		private double PoissonsRatio;
		//public Node[] nodes;
		private double[,] nodesCoords = new double[6, 3];
		private double[,] Dir;
		private Matrix LocalNodes = Matrix.CreateZero(6, 3);
		//Transformation Transform;
		private double Thickness;
		private int gaussOrder;
		private double x = 1.0;

		private double distance12;
		private double distance23;
		private double distance31;
		private double[] directionCosinesX = new double[3];
		private double[] directionCosinesY = new double[3];
		private double areaOfTriangle;

		public IReadOnlyList<INode> Nodes { get; }

		public int SubdomainID { get; set; }


		public MohrTri6(IReadOnlyList<INode> nodes, ElasticMaterial3D material, double thickness, TriangleQuadratureSymmetricGaussian integration)
		{
			this.YoungsModulus = material.YoungModulus;
			this.PoissonsRatio = material.PoissonRatio;
			this.Thickness = thickness;
			Nodes = nodes;
			for (int i = 0; i < nodes.Count(); i++)
			{
				this.nodesCoords[i, 0] = nodes[i].X;
				this.nodesCoords[i, 1] = nodes[i].Y;
				this.nodesCoords[i, 2] = nodes[i].Z;
			}
			//A1
			//this.Transform = new Transformation(Nodes);
			//Matrix2D LocalNodesTemp = Transform.GlobalToLocal;
			(double[,] elc, double[,] dir) = DirvecT3(nodesCoords);

			for (int i = 0; i < 6; i++)
			{
				for (int j = 0; j < 3; j++)
				{
					//A.1
					//this.LocalNodes[i, j] = LocalNodesTemp[i, j];
					this.LocalNodes[i, j] = elc[i, j];
				}
			}

			this.Dir = new double[3, 3];
			for (int i = 0; i < 3; i++)
			{
				for (int j = 0; j < 3; j++)
				{
					this.Dir[i, j] = dir[j,i];
				}
			}


			this.integration = integration;
			materialsAtGaussPoints = new ElasticMaterial3D[integration.IntegrationPoints.Count];
			for (int i = 0; i < integration.IntegrationPoints.Count; i++)
			{
				//GaussPoint2D gp = integration.IntegrationPoints[i];
				materialsAtGaussPoints[i] = material.Clone();
			}


		}

		public MohrTri6(IReadOnlyList<INode> nodes, ElasticMaterial3D material, double thickness, TriangleQuadratureSymmetricGaussian integration, double x)
		{
			this.YoungsModulus = material.YoungModulus;
			this.PoissonsRatio = material.PoissonRatio;
			this.Thickness = thickness;
			Nodes = nodes;
			for (int i = 0; i < nodes.Count(); i++)
			{
				this.nodesCoords[i, 0] = nodes[i].X;
				this.nodesCoords[i, 1] = nodes[i].Y;
				this.nodesCoords[i, 2] = nodes[i].Z;
			}
			//A1
			//this.Transform = new Transformation(Nodes);
			//Matrix2D LocalNodesTemp = Transform.GlobalToLocal;
			(double[,] elc, double[,] dir) = DirvecT3(nodesCoords);

			for (int i = 0; i < 6; i++)
			{
				for (int j = 0; j < 3; j++)
				{
					//A.1
					//this.LocalNodes[i, j] = LocalNodesTemp[i, j];
					this.LocalNodes[i, j] = elc[i, j];
				}
			}

			this.Dir = new double[3, 3];
			for (int i = 0; i < 3; i++)
			{
				for (int j = 0; j < 3; j++)
				{
					this.Dir[i, j] = dir[j, i];
				}
			}

			this.integration = integration;
			materialsAtGaussPoints = new ElasticMaterial3D[integration.IntegrationPoints.Count];
			for (int i = 0; i < integration.IntegrationPoints.Count; i++)
			{
				//GaussPoint2D gp = integration.IntegrationPoints[i];
				materialsAtGaussPoints[i] = material.Clone();
			}
			this.x = x;

		}

		public CellType CellType { get; } = CellType.Unknown;

		public double Distance12
		{
			get
			{
				distance12 = Math.Pow(LocalNodes[1, 0] - LocalNodes[0, 0], 2);
				distance12 += Math.Pow(LocalNodes[1, 1] - LocalNodes[0, 1], 2);
				distance12 += Math.Pow(LocalNodes[1, 2] - LocalNodes[0, 2], 2);
				distance12 = Math.Pow(distance12, 0.5);
				return distance12;
			}
		}

		public double Distance23
		{
			get
			{
				distance23 = Math.Pow(LocalNodes[2, 0] - LocalNodes[1, 0], 2);
				distance23 += Math.Pow(LocalNodes[2, 1] - LocalNodes[1, 1], 2);
				distance23 += Math.Pow(LocalNodes[2, 2] - LocalNodes[1, 2], 2);
				distance23 = Math.Pow(distance23, 0.5);
				return distance23;
			}
		}

		public double Distance31
		{
			get
			{
				distance31 = Math.Pow(LocalNodes[0, 0] - LocalNodes[2, 0], 2);
				distance31 += Math.Pow(LocalNodes[0, 1] - LocalNodes[2, 1], 2);
				distance31 += Math.Pow(LocalNodes[0, 2] - LocalNodes[2, 2], 2);
				distance31 = Math.Pow(distance31, 0.5);
				return distance31;

			}
		}

		public double[] DirectionCosinesX
		{
			get
			{
				directionCosinesX[0] = (LocalNodes[1, 0] - LocalNodes[0, 0]) / this.Distance12;
				directionCosinesX[1] = (LocalNodes[2, 0] - LocalNodes[1, 0]) / this.Distance23;
				directionCosinesX[2] = (LocalNodes[0, 0] - LocalNodes[2, 0]) / this.Distance31;
				return directionCosinesX;
			}
		}

		public double[] DirectionCosinesY
		{
			get
			{
				directionCosinesY[0] = (LocalNodes[1, 1] - LocalNodes[0, 1]) / this.Distance12;
				directionCosinesY[1] = (LocalNodes[2, 1] - LocalNodes[1, 1]) / this.Distance23;
				directionCosinesY[2] = (LocalNodes[0, 1] - LocalNodes[2, 1]) / this.Distance31;
				return directionCosinesY;
			}
		}

		public double AreaOfTriangle
		{
			get
			{
				areaOfTriangle = this.Distance12 * this.Distance23 * (this.DirectionCosinesX[0] * this.DirectionCosinesY[1] - this.DirectionCosinesX[1] * this.DirectionCosinesY[0]);
				return areaOfTriangle;
			}
		}

		public Matrix Hmatrix
		{
			get
			{
				double alpha = Math.Pow(this.Distance23, 2) + Math.Pow(this.Distance31, 2) - Math.Pow(this.Distance12, 2);
				alpha = Math.Acos(alpha / (2.0 * this.Distance23 * this.Distance31));
				double beta = Math.Pow(this.Distance12, 2) + Math.Pow(this.Distance31, 2) - Math.Pow(this.Distance23, 2);
				beta = Math.Acos(beta / (2.0 * this.Distance12 * this.Distance31));
				double gamma = Math.Pow(this.Distance12, 2) + Math.Pow(this.Distance23, 2) - Math.Pow(this.Distance31, 2);
				gamma = Math.Acos(gamma / (2.0 * this.Distance12 * this.Distance23));

				double[,] Wdouble = { {1.0,Math.Pow(Math.Cos(gamma),2), Math.Pow(Math.Cos(beta), 2) },
									  { Math.Pow(Math.Cos(gamma),2),1.0,Math.Pow(Math.Cos(alpha),2)},
									  { Math.Pow(Math.Cos(beta),2),Math.Pow(Math.Cos(alpha),2),1.0} };
				Matrix WMatrix = Matrix.CreateFromArray(Wdouble);
				Matrix Winv = WMatrix.Invert();
				double[] cX = this.DirectionCosinesX;
				double[] cY = this.DirectionCosinesY;
				double[,] Cdouble = { {Math.Pow(cX[0],2), Math.Pow(cY[0], 2),2.0*cX[0]*cY[0] },
									  {Math.Pow(cX[1],2), Math.Pow(cY[1], 2),2.0*cX[1]*cY[1] },
									  {Math.Pow(cX[2],2), Math.Pow(cY[2], 2),2.0*cX[2]*cY[2] },};
				Matrix CMatrix = Matrix.CreateFromArray(Cdouble);

				Matrix CTranspose = CMatrix.Transpose();
				Matrix hMatrix = CTranspose * Winv;
				return hMatrix;
			}
		}

		public Matrix TgMatrix
		{
			get
			{
				double L12 = this.Distance12;
				double L23 = this.Distance23;
				double L31 = this.Distance31;
				double[] cX = this.DirectionCosinesX;
				double[] cY = this.DirectionCosinesY;
				double Delta = this.AreaOfTriangle;
				double[,] tempTg = new double[2, 3];
				tempTg[0, 0] = (cY[1] * L12 * L23 - cY[2] * L31 * L12) / (6 * Delta);
				tempTg[1, 0] = (cX[2] * L12 * L31 - cX[1] * L23 * L12) / (6 * Delta);
				tempTg[0, 1] = (cY[2] * L31 * L23 - cY[0] * L23 * L12) / (6 * Delta);
				tempTg[1, 1] = (cX[0] * L12 * L23 - cX[2] * L23 * L31) / (6 * Delta);
				tempTg[0, 2] = (cY[0] * L12 * L31 - cY[1] * L31 * L23) / (6 * Delta);
				tempTg[1, 2] = (cX[1] * L23 * L31 - cX[0] * L31 * L12) / (6 * Delta);
				Matrix tgMatrix = Matrix.CreateFromArray(tempTg);
				return tgMatrix;
			}
		}

		public double[] AreaCoordinates(double r, double s)
		{
			double[] areaCoordinates = { 1.0 - r - s, r, s };
			return areaCoordinates;
		}

		public double[] ShapeFunctions(double[] L)
		{
			double[] shapeFunctions = { L[0] * (2 * L[0] - 1), L[1] * (2 * L[1] - 1), L[2] * (2 * L[2] - 1),
									   4 * L[0] * L[1], 4 * L[1] * L[2], 4 * L[0] * L[2] };
			return shapeFunctions;
		}

		public double[] ShapeFunctionsDer1(double[] L)
		{
			double[] der1 = { 4 * L[0] - 1, 0, 4 * L[0] + 4 * L[1] - 3, 4 * L[1], -4 * L[1], 4 - 8 * L[0] - 4 * L[1] };
			return der1;
		}

		public double[] ShapeFunctionsDer2(double[] L)
		{
			double[] der2 = { 0, 4 * L[1] - 1, 4 * L[0] + 4 * L[1] - 3, 4 * L[0], 4 - 4 * L[0] - 8 * L[1], -4 * L[0] };
			return der2;
		}

		public double[] ShapeFunctionsDera(double[] L)
		{
			double L21 = this.Distance12;
			double[] dera = { (1 - 4 * L[0]) / L21, (4 * L[1] - 1) / L21, 0, (4 * L[0] - 4 * L[1]) / L21, 4 * L[2] / L21, -4 * L[2] / L21 };
			return dera;
		}

		public double[] ShapeFunctionsDerb(double[] L)
		{
			double L23 = this.Distance23;
			double[] derb = { 0, (1 - 4 * L[1]) / L23, (4 * L[2] - 1) / L23, -4 * L[0] / L23, (4 * L[1] - 4 * L[2]) / L23, 4 * L[0] / L23 };
			return derb;
		}

		public double[] ShapeFunctionsDerc(double[] L)
		{
			double L31 = this.Distance31;
			double[] derc = { (4 * L[0] - 1) / L31, 0, (1 - 4 * L[2]) / L31, 4 * L[1] / L31, -4 * L[1] / L31, (4 * L[2] - 4 * L[0]) / L31 };
			return derc;
		}

		public Matrix D
		{
			get
			{
				double constant = (this.YoungsModulus * this.Thickness) / (12 * (1 - Math.Pow(this.PoissonsRatio, 2)));
				double[,] tempD = { { constant *Math.Pow(this.Thickness,2), constant * this.PoissonsRatio*Math.Pow(this.Thickness, 2),0,0,0 },
									 {constant * this.PoissonsRatio*Math.Pow(this.Thickness, 2),constant *Math.Pow(this.Thickness,2),0,0,0 },
									 {0,0,0.5*(1-this.PoissonsRatio)*constant *Math.Pow(this.Thickness,2),0,0 },
									 {0,0,0,5*(1-this.PoissonsRatio)*constant,0 },
									 {0,0,0,0,5*(1-this.PoissonsRatio)*constant } };
				Matrix DMatrix = Matrix.CreateFromArray(tempD);	
				return DMatrix;
			}
		}

		public Matrix Dm
		{
			get
			{
				double constant = (this.YoungsModulus * this.Thickness / (1 - Math.Pow(this.PoissonsRatio, 2)));
				double[,] tempDm = { {constant,constant*this.PoissonsRatio,0 },
									 { constant*this.PoissonsRatio,constant,0},
									 { 0,0,constant*(1-this.PoissonsRatio)/2}};
				Matrix DmMatrix = Matrix.CreateFromArray(tempDm);
				return DmMatrix;
			}
		}

		public Matrix Bmembrane(double[] L)
		{
			double Delta = this.AreaOfTriangle;
			double[,] tempInvJac = { {(LocalNodes[1,1]-LocalNodes[2,1])/(2*Delta),(LocalNodes[2,1]-LocalNodes[0,1])/(2*Delta) },
									 { (LocalNodes[2,0]-LocalNodes[1,0])/(2*Delta),(LocalNodes[0,0]-LocalNodes[2,0])/(2*Delta)} };
			Matrix invJac = Matrix.CreateFromArray(tempInvJac);
			double[] N1 = ShapeFunctionsDer1(L);
			double[] N2 = ShapeFunctionsDer2(L);
			double[,] tempS = { {N1[0],N1[1],N1[2],N1[3],N1[4],N1[5] },
								{N2[0],N2[1],N2[2],N2[3],N2[4],N2[5] } };
			Matrix S = Matrix.CreateFromArray(tempS);
			Matrix G = invJac * S;
			double[,] tempBm = { { G[0,0],0,G[0,1],0,G[0,2],0,G[0,3],0,G[0,4],0,G[0,5],0},
								  { 0,G[1,0],0,G[1,1],0,G[1,2],0,G[1,3],0,G[1,4],0,G[1,5]},
								  { G[1,0],G[0,0],G[1,1],G[0,1],G[1,2],G[0,2],G[1,3],G[0,3],G[1,4],G[0,4],G[1,5],G[0,5],} };
			Matrix bmembrane = Matrix.CreateFromArray(tempBm);
			return bmembrane;
		}

		public Matrix Bmatrix(double[] L)
		{
			Matrix Bb = Matrix.CreateZero(3, 18);
			Matrix Bs = Matrix.CreateZero(3, 18);
			double[] cX = this.DirectionCosinesX;
			double[] cY = this.DirectionCosinesY;

			double[] N = ShapeFunctions(L);
			double[] Na = ShapeFunctionsDera(L);
			double[] Nb = ShapeFunctionsDerb(L);
			double[] Nc = ShapeFunctionsDerc(L);
			double[,] Nabc = new double[3, 6];
			for (int i = 0; i < 6; i++)
			{
				Nabc[0, i] = Na[i];
				Nabc[1, i] = Nb[i];
				Nabc[2, i] = Nc[i];
			}
			for (int j = 0; j < 6; j++)
			{
				for (int i = 0; i < 3; i++)
				{
					Bb[i, j * 3] = 0.0;
					Bb[i, j * 3 + 1] = cX[i] * Nabc[i, j];
					Bb[i, j * 3 + 2] = cY[i] * Nabc[i, j];
					Bs[i, j * 3] = Nabc[i, j];
					Bs[i, j * 3 + 1] = -cX[i] * N[j];
					Bs[i, j * 3 + 2] = -cY[i] * N[j];
				}
			}
			Matrix H = this.Hmatrix;
			Matrix Tg = this.TgMatrix;
			Matrix tempBb = H * Bb;
			Matrix tempBs = Tg * Bs;
			Matrix bmatrix = Matrix.CreateZero(5, 18);
			for (int j = 0; j < 18; j++)
			{
				for (int i = 0; i < 3; i++)
				{
					bmatrix[i, j] = tempBb[i, j];
				}
				for (int i = 0; i < 2; i++)
				{
					bmatrix[i + 3, j] = tempBs[i, j];
				}
			}
			return bmatrix;
		}

		public void ResetMaterialModified()
		{
			foreach (var material in materialsAtGaussPoints) material.ResetModified();
		}

		//public Tuple<double[], double[]> CalculateStresses(Element element, double[] localDisplacements, double[] localdDisplacements)
		//{
		//	throw new NotImplementedException();
		//}

		double[] localDisplacements;
		public Tuple<double[], double[]> CalculateResponse(double[] localDisplacements)
		{
			this.localDisplacements = localDisplacements.Copy();
			return new Tuple<double[], double[]>(new double[0], new double[0]);

		}

		public double[] CalculateResponseIntegral()
		{

			//return DiffusionMatrix().Add(ConvectionMatrix()).Add(ProductionMatrix());
			double[] calculatedRepsonseIntegralVector = StiffnessMatrix().Multiply(localDisplacements);
			

			return calculatedRepsonseIntegralVector;
		}


		//public double[] CalculateForces(Element element, double[] localDisplacements, double[] localdDisplacements)
		//{
		//	throw new NotImplementedException();
		//}

		//public double[] CalculateForcesForLogging(Element element, double[] localDisplacements)
		//{
		//	throw new NotImplementedException();
		//}

		public double[] CalculateResponseIntegralForLogging(double[] localDisplacements)
		{
			throw new NotImplementedException();
		}

		//public double[] CalculateAccelerationForces(Element element, IList<MassAccelerationLoad> loads)
		//{
		//	throw new NotImplementedException();
		//}

		

		public void SaveConstitutiveLawState(IHaveState externalState)
		{
			//

		}

		public void ClearConstitutiveLawState()
		{
			throw new NotImplementedException();
		}

		public void ClearConstitutiveLawStresses()
		{
			throw new NotImplementedException();
		}

		public void ClearMaterialState()
		{
			foreach (var material in materialsAtGaussPoints) material.ClearState();
		}

		public void ClearMaterialStresses()
		{
			foreach (var material in materialsAtGaussPoints) material.ClearStresses();
		}

		public IMatrix StiffnessMatrix()
		{
			Matrix Kelement = this.Stiffness;
			//Matrix2D Dir = Transform.DirectionMatrix;
			Matrix TransformationMatrix = Matrix.CreateZero(30, 30);
			for (int i = 0; i < 6; i++)
			{
				for (int j = 0; j < 3; j++)
				{
					for (int k = 0; k < 3; k++)
					{
						TransformationMatrix[i * 5 + j, i * 5 + k] = Dir[j, k];
					}
				}
				for (int j = 0; j < 2; j++)
				{
					for (int k = 0; k < 2; k++)
					{
						TransformationMatrix[i * 5 + j + 3, i * 5 + k + 3] = Dir[j, k];
					}
				}
			}
			Matrix TransformationMatrixT = TransformationMatrix.Transpose();
			Matrix KelementGlobal = TransformationMatrixT * Kelement * TransformationMatrix;
			return KelementGlobal;
		}

		public virtual IMatrix MassMatrix()
		{
			throw new NotImplementedException();
		}

		public virtual IMatrix DampingMatrix()
		{
			throw new NotImplementedException();
		}

		public virtual IReadOnlyList<IReadOnlyList<IDofType>> GetElementDofTypes() => dofTypes;


		public Matrix Stiffness
		{
			get
			{
				Matrix Kelem = Matrix.CreateZero(30, 30);
				for (int i = 0; i < 30; i++)
				{
					for (int j = 0; j < 30; j++)
					{
						Kelem[i, j] = 0.0;
					}
				}
				int iGauss = 0;
				double Delta = this.AreaOfTriangle;
				int[] indexm = { 0, 1, 5, 6, 10, 11, 15, 16, 20, 21, 25, 26 };
				int[] indexbs = { 2, 3, 4, 7, 8, 9, 12, 13, 14, 17, 18, 19, 22, 23, 24, 27, 28, 29 };
				foreach (var Gauss in integration.IntegrationPoints)
				{
					double[] L = AreaCoordinates(Gauss.Xi, Gauss.Eta);
					Matrix B = Bmatrix(L);
					Matrix Bt = B.Transpose();
					Matrix Bm = Bmembrane(L);
					Matrix Bmt = Bm.Transpose();
					Matrix tempBS = Bt * this.D * B;
					Matrix tempM = Bmt * this.Dm * Bm;
					tempBS = tempBS * (2.0 * Gauss.Weight * Delta);
					tempM = tempM * (2.0 * Gauss.Weight * Delta);
					for (int i = 0; i < 12; i++)
					{
						for (int j = 0; j < 12; j++)
						{ Kelem[indexm[i], indexm[j]] = Kelem[indexm[i], indexm[j]] + tempM[i, j]; }
					}
					for (int i = 0; i < 18; i++)
					{
						for (int j = 0; j < 18; j++)
						{ Kelem[indexbs[i], indexbs[j]] = Kelem[indexbs[i], indexbs[j]] + tempBS[i, j]; }
					}
					iGauss++;
				}
				return Kelem * x;
			}
		}

		public int ID { get; set; }

		public ElementDimensions ElementDimensions => throw new NotImplementedException();

		//public bool MaterialModified
		//{
		//	get
		//	{
		//		foreach (ElasticMaterial3D material in materialsAtGaussPoints)
		//			if (material.Modified)
		//				return true;
		//		return false;
		//	}
		//}

		public IElementDofEnumerator DofEnumerator { get; set; } = new GenericDofEnumerator();


		public Matrix StiffnessMatrixForOptimization()
		{
			Matrix Kelement = this.Stiffness;
			
			Matrix TransformationMatrix = Matrix.CreateZero(30, 30);
			for (int i = 0; i < 6; i++)
			{
				for (int j = 0; j < 3; j++)
				{
					for (int k = 0; k < 3; k++)
					{
						TransformationMatrix[i * 5 + j, i * 5 + k] = Dir[j, k];
					}
				}
				for (int j = 0; j < 2; j++)
				{
					for (int k = 0; k < 2; k++)
					{
						TransformationMatrix[i * 5 + j + 3, i * 5 + k + 3] = Dir[j, k];
					}
				}
			}
			Matrix TransformationMatrixT = TransformationMatrix.Transpose();
			Matrix KelementGlobal = TransformationMatrixT * Kelement * TransformationMatrix;
			return KelementGlobal;
		}

		public IMatrix PhysicsMatrix()
		{
			return StiffnessMatrix();
		}

		public static double Distance(double[] a, double[] b)
		{
			return Math.Sqrt(Math.Pow(a[0] - b[0], 2) +
							 Math.Pow(a[1] - b[1], 2) +
							 Math.Pow(a[2] - b[2], 2));
		}


		public static double[] CrossProduct(double[] a, double[] b)
		{
			return new double[]
			{
			a[1] * b[2] - a[2] * b[1],
			b[0] * a[2] - a[0] * b[2],
			a[0] * b[1] - a[1] * b[0]
			};
		}

		public (double[,]elc, double[,] dir) DirvecT3(double[,] elncoor)
		{
			double[,] dir = new double[3, 3];
			double[,] elc = new double[3, 3];

			double[] v1 = { elncoor[1, 0] - elncoor[0, 0], elncoor[1, 1] - elncoor[0, 1], elncoor[1, 2] - elncoor[0, 2] };
			double v1Length = Distance(v1, new double[] { 0, 0, 0 });
			dir[0, 0] = v1[0] / v1Length;
			dir[0, 1] = v1[1] / v1Length;
			dir[0, 2] = v1[2] / v1Length;

			double[] v2 = { elncoor[2, 0] - elncoor[0, 0], elncoor[2, 1] - elncoor[0, 1], elncoor[2, 2] - elncoor[0, 2] };
			double[] crossProd = CrossProduct(v1, v2);
			double crossProdLength = Distance(crossProd, new double[] { 0, 0, 0 });
			dir[2, 0] = crossProd[0] / crossProdLength;
			dir[2, 1] = crossProd[1] / crossProdLength;
			dir[2, 2] = crossProd[2] / crossProdLength;

			double[] crossProd2 = CrossProduct(new double[] { dir[2, 0], dir[2, 1], dir[2, 2] }, new double[] { dir[0, 0], dir[0, 1], dir[0, 2] });
			dir[1, 0] = crossProd2[0];
			dir[1, 1] = crossProd2[1];
			dir[1, 2] = crossProd2[2];

			dir = TransposeMatrix(dir);

			double[,] dirTransposed = TransposeMatrix(dir);
			double[,] elncoorTransposed = TransposeMatrix(elncoor);
			elc = MatrixMultiply(dirTransposed, elncoorTransposed);
			elc = TransposeMatrix(elc);

			return (elc, dir);
		}

		private static double[,] TransposeMatrix(double[,] matrix)
		{
			int rows = matrix.GetLength(0);
			int cols = matrix.GetLength(1);
			double[,] transposed = new double[cols, rows];
			for (int i = 0; i < rows; i++)
			{
				for (int j = 0; j < cols; j++)
				{
					transposed[j, i] = matrix[i, j];
				}
			}
			return transposed;
		}

		private static double[,] MatrixMultiply(double[,] a, double[,] b)
		{
			int aRows = a.GetLength(0);
			int aCols = a.GetLength(1);
			int bRows = b.GetLength(0);
			int bCols = b.GetLength(1);
			if (aCols != bRows)
				throw new ArgumentException("Invalid matrix dimensions for multiplication.");

			double[,] result = new double[aRows, bCols];
			for (int i = 0; i < aRows; i++)
			{
				for (int j = 0; j < bCols; j++)
				{
					result[i, j] = 0;
					for (int k = 0; k < aCols; k++)
					{
						result[i, j] += a[i, k] * b[k, j];
					}
				}
			}
			return result;
		}

		public IEnumerable<IEnumerable<double>> InterpolateElementModelQuantities(IEnumerable<IElementModelQuantity<IStructuralDofType>> quantities, IEnumerable<double[]> coordinates) =>
			throw new NotImplementedException();
		public IEnumerable<double[]> IntegrateElementModelQuantities(IEnumerable<IElementModelQuantity<IStructuralDofType>> quantities) =>
			throw new NotImplementedException();
	}
}





