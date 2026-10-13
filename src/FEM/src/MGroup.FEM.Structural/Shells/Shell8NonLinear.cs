using System;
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
using MGroup.MSolve.Geometry.Coordinates;

//TODO: move stuff to Shell8DirectionVectorUtilities
namespace MGroup.FEM.Structural.Shells
{
	/// <summary>
	/// Shell elements for 3d problems with material and geometric nonlinearities. Out of plane shear deformation of the modeled shell structure is assumpted.
	/// Authors: Gerasimos Sotiropoulos
	/// </summary>//
	public class Shell8NonLinear : IStructuralElementType
	{
		protected static readonly IDofType[] defaultNodalDofTypes =
		{
			StructuralDof.TranslationX,
			StructuralDof.TranslationY,
			StructuralDof.TranslationZ,
			StructuralDof.RotationX,
			StructuralDof.RotationY
		};
		protected readonly static IDofType[] nodalDOFTypes = new IDofType[] { StructuralDof.TranslationX, StructuralDof.TranslationY, StructuralDof.TranslationZ, StructuralDof.RotationX, StructuralDof.RotationY };
		protected readonly static IDofType[][] dofTypes = new IDofType[][] { nodalDOFTypes, nodalDOFTypes, nodalDOFTypes,
			nodalDOFTypes, nodalDOFTypes, nodalDOFTypes, nodalDOFTypes, nodalDOFTypes };
		protected readonly IShellMaterial[] materialsAtGaussPoints;
		protected IElementDofEnumerator dofEnumerator = new GenericDofEnumerator();

		public double[][] oVn_i { get; set; }
		public double[] tk { get; set; }

		/// <summary>
		/// Optional element-level first tangent/direction vector.
		/// If both ElementDirectionVectorV1 and ElementDirectionVectorV2 are defined,
		/// they override the nodal direction vectors calculated from natural derivatives.
		/// </summary>
		public double[] ElementDirectionVectorV1 { get; set; } = null;

		/// <summary>
		/// Optional element-level second tangent/direction vector.
		/// If both ElementDirectionVectorV1 and ElementDirectionVectorV2 are defined,
		/// they override the nodal direction vectors calculated from natural derivatives.
		/// </summary>
		public double[] ElementDirectionVectorV2 { get; set; } = null;

		private int nGaussPoints;

		private double[] integrationCoefficient;
		private double[][] tU;   //dimensions 8 arrays of six elements
		private double[][] tUvec;//dimensions 8 arrays of six elements

		// updating element configurations (NESSESARY for UpdateCoordinateData method)
		// auxiliary fields for calculating element iterative rotations
		private double[] ak_total = new double[8];
		private double[] bk_total = new double[8];

		private double[][] GLvec; // TODO possibly gl_vec_last_converged can be saved too if strains aren't handled in tthe current way by shell material classes
		private double[][] smallStrainVec; // Postprocessing only
		private double[][] lastStresses;
		public bool logStrains { get; set; } = false;
		public double[][] lastConvergedStrains { get; private set; }
		public double[][] lastConvergedSmallStrains { get; private set; }
		private int stiffnessCase = 1;



		public Shell8NonLinear(IReadOnlyList<INode> nodes, IShellMaterial material, IQuadrature3D quadratureForStiffness)
		{
			this.Interpolation = InterpolationShell8.UniqueInstance;
			this.QuadratureForStiffness = quadratureForStiffness;
			this.nGaussPoints = quadratureForStiffness.IntegrationPoints.Count;
			lastStresses = new double[nGaussPoints][];
			Nodes = nodes;
			materialsAtGaussPoints = new IShellMaterial[nGaussPoints];
			for (int i = 0; i < nGaussPoints; i++)
			{
				lastStresses[i] = new double[123];
				materialsAtGaussPoints[i] = (IShellMaterial)material.Clone();
			}
		}

		public InterpolationShell8 Interpolation { get; }
		public IQuadrature3D QuadratureForStiffness { get; }

		public CellType CellType { get; } = CellType.Unknown;
		public int ID { get; set; }
		public int SubdomainID { get; set; }
		public IReadOnlyList<INode> Nodes { get; }

		public ElementDimensions ElementDimensions => ElementDimensions.ThreeD;
		public IElementDofEnumerator DofEnumerator
		{
			get { return dofEnumerator; }
			set { dofEnumerator = value; }
		}

		public enum ShellRotationOverride
		{
			None,           // default node DOFs
			BreakRotationX, // RX -> RZ
			BreakRotationY  // RY -> RZ
		}

		private ShellRotationOverride[] rotationOverrides = null;

		public ShellRotationOverride[] RotationOverrides
		{
			get => rotationOverrides;
			set
			{
				if (value != null && value.Length != 8)
					throw new ArgumentException("Shell8Disp requires 8 override entries.");

				rotationOverrides = value;
			}
		}

		public virtual IReadOnlyList<IReadOnlyList<IDofType>> GetElementDofTypes()
		{
			var elementDofs = new IDofType[8][];

			for (int node = 0; node < 8; ++node)
			{
				var ov = rotationOverrides == null
					? ShellRotationOverride.None
					: rotationOverrides[node];

				elementDofs[node] = BuildNodeDofs(ov);
			}

			return elementDofs;
		}

		private static IDofType[] BuildNodeDofs(ShellRotationOverride ov)
		{
			var dofs = new IDofType[]
			{
				StructuralDof.TranslationX,
				StructuralDof.TranslationY,
				StructuralDof.TranslationZ,
				StructuralDof.RotationX,
				StructuralDof.RotationY
			};

			switch (ov)
			{
				case ShellRotationOverride.BreakRotationX:
					dofs[3] = StructuralDof.RotationZ;
					break;

				case ShellRotationOverride.BreakRotationY:
					dofs[4] = StructuralDof.RotationZ;
					break;
			}

			return dofs;
		}

		//public bool ConstitutiveLawModified
		//{
		//	get
		//	{
		//		foreach (IShellMaterial material in materialsAtGaussPoints)
		//			if (material.IsCurrentStateDifferent()) return true;
		//		return false;
		//	}
		//}

		private Matrix[] GetBL11a(Matrix[] J_0inv)
		{
			Matrix[] BL11a;
			BL11a = new Matrix[nGaussPoints];
			for (int j = 0; j < nGaussPoints; j++)
			{ BL11a[j] = Matrix.CreateZero(6, 9); }
			for (int j = 0; j < nGaussPoints; j++)
			{
				for (int k = 0; k < 6; k++)
				{
					for (int l = 0; l < 9; l++)
					{ BL11a[j][k, l] = 0; }
				}

				for (int k = 0; k < 3; k++)
				{
					for (int l = 0; l < 3; l++)
					{ BL11a[j][k, 3 * k + l] = J_0inv[j][k, l]; }
				}

				//calculating [4,4]:[4,6] and [5,7]:[5,9]
				for (int k = 0; k < 2; k++)
				{
					for (int l = 0; l < 3; l++)
					{ BL11a[j][3 + k, 3 + 3 * k + l] = J_0inv[j][k, l]; }
				}

				//calculating  [4,1]:[4,3] and [5,4]:[5,6]
				for (int k = 0; k < 2; k++)
				{
					for (int l = 0; l < 3; l++)
					{ BL11a[j][3 + k, 3 * k + l] = J_0inv[j][1 + k, l]; }
				}

				for (int l = 0; l < 3; l++)
				{ BL11a[j][5, l] = J_0inv[j][2, l]; }

				for (int l = 0; l < 3; l++)
				{ BL11a[j][5, 6 + l] = J_0inv[j][0, l]; }
			}

			return BL11a;
		}

		private Matrix[] GetBL12(Matrix[] J_0inv)
		{
			Matrix[] BL12;
			BL12 = new Matrix[nGaussPoints];
			for (int j = 0; j < nGaussPoints; j++)
			{ BL12[j] = Matrix.CreateZero(9, 9); }
			for (int j = 0; j < nGaussPoints; j++)
			{
				for (int k = 0; k < 9; k++)
				{
					for (int l = 0; l < 9; l++) BL12[j][k, l] = 0;
				}

				for (int k = 0; k < 3; k++)
				{
					for (int l = 0; l < 3; l++)
					{ BL12[j][k, 3 * k + l] = J_0inv[j][0, l]; }
				}

				for (int k = 0; k < 3; k++)
				{
					for (int l = 0; l < 3; l++)
					{ BL12[j][3 + k, 3 * k + l] = J_0inv[j][1, l]; }
				}

				for (int k = 0; k < 3; k++)
				{
					for (int l = 0; l < 3; l++)
					{ BL12[j][6 + k, 3 * k + l] = J_0inv[j][2, l]; }
				}
			}

			return BL12;
		}

		private Matrix[] GetBL13(IReadOnlyList<Matrix> shapeFunctionDerivatives, double[][] tUvec, Matrix[] J_0a)
		{
			Matrix[] BL13;
			BL13 = new Matrix[nGaussPoints];
			for (int j = 0; j < nGaussPoints; j++)
			{ BL13[j] = Matrix.CreateZero(9, 40); }
			for (int j = 0; j < nGaussPoints; j++)
			{

				//columns 1:3
				for (int m = 0; m < 8; m++)
				{
					for (int k = 0; k < 3; k++)
					{
						for (int l = 0; l < 2; l++)
						{
							BL13[j][3 * k + l, 5 * m + k] = shapeFunctionDerivatives[j][m, l];
						}
					}
				}

				//columns 4:5
				for (int m = 0; m < 8; m++)
				{
					for (int k = 0; k < 3; k++)
					{
						for (int l = 0; l < 3; l++)
						{
							BL13[j][3 * k + l, 5 * m + 3] = -J_0a[j][l, m * 2 + 1] * tUvec[m][3 + k];
							BL13[j][3 * k + l, 5 * m + 4] = +J_0a[j][l, m * 2 + 1] * tUvec[m][k];
						}
					}
				}
			}

			return BL13;
		}

		private Matrix[] GetBNL1(Matrix[] J_0inv)
		{
			Matrix[] BNL1;
			BNL1 = new Matrix[nGaussPoints];
			for (int j = 0; j < nGaussPoints; j++)
			{ BNL1[j] = Matrix.CreateZero(9, 9); }
			for (int j = 0; j < nGaussPoints; j++)
			{
				for (int m = 0; m < 3; m++)
				{
					for (int k = 0; k < 3; k++)
					{
						for (int l = 0; l < 3; l++)
						{ BNL1[j][3 * m + k, 3 * m + l] = J_0inv[j][k, l]; }
					}
				}
			}

			return BNL1;
		}

		private void CalculateInitialConfigurationData(out double[][] tx_i)
		{
			double[] E;
			double[] ni;
			IReadOnlyList<double[]> shapeFunctions = Interpolation.EvaluateFunctionsAtGaussPoints(QuadratureForStiffness);
			IReadOnlyList<Matrix> shapeFunctionsDerivatives = Interpolation.EvaluateNaturalGradientsAtGaussPoints(QuadratureForStiffness);
			(Matrix[] ll1, Matrix[] J_0a) = JacobianShell8Calculations.Getll1AndJ_0a(
				QuadratureForStiffness, tk, shapeFunctions, shapeFunctionsDerivatives);
			//TODO J_0, J_0b etc. can be cached for not large scale models
			var nodalNaturalPoints = new NaturalPoint[8]
				{new NaturalPoint(1,1,0),
				new NaturalPoint(-1,1,0),
				new NaturalPoint(-1,-1,0),
				new NaturalPoint(1,-1,0),
				new NaturalPoint(0,1,0),
				new NaturalPoint(-1,0,0),
				new NaturalPoint(0,-1,0),
				new NaturalPoint(1,0,0),
			};

			tx_i = new double[8][];
			(tU, tUvec) = Shell8DirectionVectorUtilities.GetInitialDirectionVectorValues(oVn_i);

			bool useElementDirectionVectorOverride =
				ElementDirectionVectorV1 != null || ElementDirectionVectorV2 != null;

			double[] elementV1 = null;
			double[] elementV2 = null;

			if (useElementDirectionVectorOverride)
			{
				if (ElementDirectionVectorV1 == null || ElementDirectionVectorV2 == null)
				{
					throw new InvalidOperationException(
						"Both ElementDirectionVectorV1 and ElementDirectionVectorV2 must be defined in order to override the natural-derivative direction calculation.");
				}

				elementV1 = Normalize3DVector(ElementDirectionVectorV1, nameof(ElementDirectionVectorV1));
				elementV2 = Normalize3DVector(ElementDirectionVectorV2, nameof(ElementDirectionVectorV2));
			}

			for (int j = 0; j < 8; j++)
			{
				tUvec[j] = new double[6];

				if (useElementDirectionVectorOverride)
				{
					tUvec[j][0] = elementV1[0];
					tUvec[j][1] = elementV1[1];
					tUvec[j][2] = elementV1[2];

					tUvec[j][3] = elementV2[0];
					tUvec[j][4] = elementV2[1];
					tUvec[j][5] = elementV2[2];

					continue;
				}

				var nodalNaturalDerivatives = Interpolation.EvaluateNaturalGradientsAt(nodalNaturalPoints[j]);
				for (int i = 0; i < nodalNaturalDerivatives.NumRows; i++)
				{
					tUvec[j][0] += nodalNaturalDerivatives[i, 0] * Nodes[i].X;
					tUvec[j][1] += nodalNaturalDerivatives[i, 0] * Nodes[i].Y;
					tUvec[j][2] += nodalNaturalDerivatives[i, 0] * Nodes[i].Z;
					tUvec[j][3] += nodalNaturalDerivatives[i, 1] * Nodes[i].X;
					tUvec[j][4] += nodalNaturalDerivatives[i, 1] * Nodes[i].Y;
					tUvec[j][5] += nodalNaturalDerivatives[i, 1] * Nodes[i].Z;
				}

				double tV1norm = Math.Sqrt(
					tUvec[j][0] * tUvec[j][0] +
					tUvec[j][1] * tUvec[j][1] +
					tUvec[j][2] * tUvec[j][2]);

				tUvec[j][0] = tUvec[j][0] / tV1norm;
				tUvec[j][1] = tUvec[j][1] / tV1norm;
				tUvec[j][2] = tUvec[j][2] / tV1norm;

				double tV2norm = Math.Sqrt(
					tUvec[j][3] * tUvec[j][3] +
					tUvec[j][4] * tUvec[j][4] +
					tUvec[j][5] * tUvec[j][5]);

				tUvec[j][3] = tUvec[j][3] / tV2norm;
				tUvec[j][4] = tUvec[j][4] / tV2norm;
				tUvec[j][5] = tUvec[j][5] / tV2norm;
			}
			double[][] oV1_i = new double[8][]; //tangent vector ''1'' initial configuration
			for (int j = 0; j < 8; j++)
			{
				tx_i[j] = new double[] { Nodes[j].X, Nodes[j].Y, Nodes[j].Z, };
				oV1_i[j] = new double[3];
				oV1_i[j][0] = tUvec[j][0];
				oV1_i[j][1] = tUvec[j][1];
				oV1_i[j][2] = tUvec[j][2];
			}
			(Matrix[] J_0inv, double[] detJ_0) =
				JacobianShell8Calculations.GetJ_0invAndDetJ_0(J_0a, Nodes, oVn_i, nGaussPoints);
			for (int j = 0; j < nGaussPoints; j++)
			{
				double[] V3 = new double[3];
				double V3_norm;
				double[] V1 = new double[3];
				double V1_norm;
				double[] V2 = new double[3];
				double V2_norm;

				for (int k = 0; k < 3; k++)
				{
					V3[k] = 0;
					V1[k] = 0;
					V2[k] = 0;
				}

				for (int k = 0; k < 8; k++)
				{
					for (int l = 0; l < 3; l++)
					{
						V3[l] += shapeFunctions[j][k] * oVn_i[k][l];
						V1[l] += shapeFunctions[j][k] * oV1_i[k][l];
					}
				}

				V3_norm = Math.Sqrt(
					V3[0] * V3[0] +
					V3[1] * V3[1] +
					V3[2] * V3[2]);

				V1_norm = Math.Sqrt(
					V1[0] * V1[0] +
					V1[1] * V1[1] +
					V1[2] * V1[2]);

				for (int l = 0; l < 3; l++)
				{
					V3[l] = V3[l] / V3_norm;
					V1[l] = V1[l] / V1_norm;
				}

				materialsAtGaussPoints[j].NormalVectorV3 = V3;
				materialsAtGaussPoints[j].TangentVectorV1 = V1;
			}

			integrationCoefficient = new double[nGaussPoints];
			for (int j = 0; j < nGaussPoints; j++)
			{
				integrationCoefficient[j] += QuadratureForStiffness.IntegrationPoints[j].Weight * detJ_0[j];
			}
		}

		private static double[] Normalize3DVector(double[] vector, string vectorName)
		{
			if (vector == null || vector.Length != 3)
			{
				throw new ArgumentException($"{vectorName} must be a non-null array with exactly 3 components.");
			}

			double norm = Math.Sqrt(
				vector[0] * vector[0] +
				vector[1] * vector[1] +
				vector[2] * vector[2]);

			if (norm == 0.0)
			{
				throw new ArgumentException($"{vectorName} cannot be the zero vector.");
			}

			return new double[]
			{
		vector[0] / norm,
		vector[1] / norm,
		vector[2] / norm
			};
		}

		private double[][,] CalculateCk(Matrix[] J_0a, double[][] tU)
		{
			double[][,] ck;
			ck = new double[nGaussPoints][,];
			for (int j = 0; j < nGaussPoints; j++)
			{
				ck[j] = new double[8, 9];
			}
			for (int j = 0; j < nGaussPoints; j++)
			{
				for (int m = 0; m < 8; m++)
				{
					for (int k = 0; k < 3; k++)
					{
						for (int l = 0; l < 3; l++)
						{
							ck[j][m, 3 * k + l] = J_0a[j][l, 2 * m + 1] * tU[m][3 + k];
						}
					}
				}
			}
			return ck;
		}

		private void CalculateStrains(double[][] tx_i)
		{
			IReadOnlyList<double[]> shapeFunctions = Interpolation.EvaluateFunctionsAtGaussPoints(QuadratureForStiffness);
			IReadOnlyList<Matrix> shapeFunctionsDerivatives = Interpolation.EvaluateNaturalGradientsAtGaussPoints(QuadratureForStiffness);
			(Matrix[] ll1, Matrix[] J_0a) = JacobianShell8Calculations.Getll1AndJ_0a(QuadratureForStiffness, tk, shapeFunctions, shapeFunctionsDerivatives);

			(Matrix[] J_0inv, double[] detJ_0) =
				JacobianShell8Calculations.GetJ_0invAndDetJ_0(J_0a, Nodes, oVn_i, nGaussPoints);

			Matrix[] J_1 = JacobianShell8Calculations.Get_J_1(nGaussPoints, tx_i, tU, J_0a);
			Matrix[] DefGradTr;
			Matrix[] GL;

			DefGradTr = new Matrix[nGaussPoints];
			GL = new Matrix[nGaussPoints];
			for (int j = 0; j < nGaussPoints; j++)
			{

				DefGradTr[j] = Matrix.CreateZero(3, 3);
				GL[j] = Matrix.CreateZero(3, 3);
			}

			GLvec = new double[nGaussPoints][];
			smallStrainVec = new double[nGaussPoints][];

			for (int j = 0; j < nGaussPoints; j++)
			{
				DefGradTr[j] = J_0inv[j] * J_1[j];

				// Infinitesimal strain: epsilon = (F + F^T)/2 - I.
				// Voigt order: xx, yy, zz, xy, yz, zx (engineering shear strains).
				smallStrainVec[j] = new double[6]
				{
					DefGradTr[j][0, 0] - 1.0,
					DefGradTr[j][1, 1] - 1.0,
					DefGradTr[j][2, 2] - 1.0,
					DefGradTr[j][0, 1] + DefGradTr[j][1, 0],
					DefGradTr[j][1, 2] + DefGradTr[j][2, 1],
					DefGradTr[j][2, 0] + DefGradTr[j][0, 2]
				};

				GL[j] = DefGradTr[j] * DefGradTr[j].Transpose();

				for (int k = 0; k < 3; k++)
				{
					GL[j][k, k] = GL[j][k, k] - 1;
				}
				GL[j].ScaleIntoThis(0.5);

				GLvec[j] = new double[6];
				for (int k = 0; k < 3; k++)
				{ GLvec[j][k] = GL[j][k, k]; }
				GLvec[j][3] = 2 * GL[j][0, 1];
				GLvec[j][4] = 2 * GL[j][1, 2];
				GLvec[j][5] = 2 * GL[j][2, 0];

			}
		}

		private double[] UpdateResponseIntegral()
		{
			IReadOnlyList<double[]> shapeFunctions = Interpolation.EvaluateFunctionsAtGaussPoints(QuadratureForStiffness);
			IReadOnlyList<Matrix> shapeFunctionsDerivatives = Interpolation.EvaluateNaturalGradientsAtGaussPoints(QuadratureForStiffness);
			(Matrix[] ll1, Matrix[] J_0a) = JacobianShell8Calculations.Getll1AndJ_0a(QuadratureForStiffness, tk, shapeFunctions, shapeFunctionsDerivatives);

			//BL11a etc. are not cached currently(declare here)
			(Matrix[] J_0inv, double[] detJ_0) =
				JacobianShell8Calculations.GetJ_0invAndDetJ_0(J_0a, Nodes, oVn_i, nGaussPoints);
			Matrix[] BL11a;
			BL11a = GetBL11a(J_0inv);
			Matrix[] BL12;
			BL12 = GetBL12(J_0inv);
			Matrix[] BL13;
			BL13 = GetBL13(shapeFunctionsDerivatives, tUvec, J_0a);

			Matrix[] BL;
			BL = new Matrix[nGaussPoints];
			Matrix[] BL01plus1_2;
			BL01plus1_2 = new Matrix[nGaussPoints];
			for (int j = 0; j < nGaussPoints; j++)
			{
				BL[j] = Matrix.CreateZero(6, 40);
				BL01plus1_2[j] = Matrix.CreateZero(6, 9);
			}


			double[][] Fxk = new double[nGaussPoints + 1][];
			for (int j = 0; j < nGaussPoints + 1; j++)
			{
				Fxk[j] = new double[40];
			}

			Matrix ll2;
			ll2 = Matrix.CreateZero(24, 3);
			for (int j = 0; j < 8; j++)
			{
				for (int k = 0; k < 3; k++)
				{
					ll2[3 * j + 0, k] = tU[j][k];
					ll2[3 * j + 1, k] = tU[j][3 + k];
					ll2[3 * j + 2, k] = oVn_i[j][k];
				}
			}

			Matrix[] l_circumflex;
			l_circumflex = new Matrix[nGaussPoints];
			for (int j = 0; j < nGaussPoints; j++)
			{ l_circumflex[j] = Matrix.CreateZero(3, 3); }
			for (int j = 0; j < nGaussPoints; j++)
			{
				l_circumflex[j] = ll1[j] * ll2;
			}

			Matrix[] BL11b;
			BL11b = new Matrix[nGaussPoints];
			for (int j = 0; j < nGaussPoints; j++)
			{ BL11b[j] = Matrix.CreateZero(9, 9); }
			for (int j = 0; j < nGaussPoints; j++)
			{

				for (int k = 0; k < 3; k++)
				{
					for (int l = 0; l < 3; l++)
					{
						for (int m = 0; m < 3; m++)
						{ BL11b[j][3 * k + l, 3 * k + m] = l_circumflex[j][l, m]; } //don;t change that
					}
				}
			}

			Matrix[] BL11;
			BL11 = new Matrix[nGaussPoints];
			for (int j = 0; j < nGaussPoints; j++)
			{
				BL11[j] = BL11a[j] * BL11b[j];
			}


			Matrix[] BL1_2;
			BL1_2 = new Matrix[nGaussPoints];
			for (int j = 0; j < nGaussPoints; j++)
			{
				BL1_2[j] = BL11[j] * BL12[j];

				for (int k = 0; k < 6; k++)
				{
					for (int l = 0; l < 9; l++)
					{
						BL01plus1_2[j][k, l] = BL1_2[j][k, l] + BL11a[j][k, l];
					}
				}

				BL[j] = BL01plus1_2[j] * BL13[j];
			}

			for (int j = 0; j < nGaussPoints; j++)
			{
				for (int k = 0; k < 40; k++)
				{
					Fxk[j][k] = 0;
					for (int m = 0; m < 6; m++)
					{ Fxk[j][k] += BL[j][m, k] * lastStresses[j][m]; }
				}
			}
			for (int k = 0; k < 40; k++)
			{
				Fxk[nGaussPoints][k] = 0;
				for (int j = 0; j < nGaussPoints; j++)
				{ Fxk[nGaussPoints][k] += integrationCoefficient[j] * Fxk[j][k]; }
			}

			return Fxk[nGaussPoints];
		}

		private Matrix UpdateKmatrices()
		{
			double[][] kck;// 1 per node and (one per Gauss point+1 for the addition) -->[GP][8 dofs_per_node*nodes]
			Matrix[] KNL;
			Matrix[] KL;
			double[][] BL01plus1_2tSPKvec;


			IReadOnlyList<double[]> shapeFunctions = Interpolation.EvaluateFunctionsAtGaussPoints(QuadratureForStiffness);
			IReadOnlyList<Matrix> shapeFunctionsDerivatives = Interpolation.EvaluateNaturalGradientsAtGaussPoints(QuadratureForStiffness);
			(Matrix[] ll1, Matrix[] J_0a) = JacobianShell8Calculations.Getll1AndJ_0a(QuadratureForStiffness, tk, shapeFunctions, shapeFunctionsDerivatives);
			(Matrix[] J_0inv, double[] detJ_0) =
				JacobianShell8Calculations.GetJ_0invAndDetJ_0(J_0a, Nodes, oVn_i, nGaussPoints);
			Matrix[] BNL1;
			BNL1 = GetBNL1(J_0inv);
			Matrix[] BL13;
			BL13 = GetBL13(shapeFunctionsDerivatives, tUvec, J_0a); //TODO: maybe cached from calcForces for problems of normal memory requirements
			double[][,] ck;
			ck = CalculateCk(J_0a, tU);

			//
			Matrix[] BL11a; //TODO: maybe cached from calcForces for problems of normal memory
			BL11a = GetBL11a(J_0inv);
			Matrix[] BL12;
			BL12 = GetBL12(J_0inv);
			//
			Matrix[] BL; //TODO: maybe cached from calcForces for problems of normal memory
			BL = new Matrix[nGaussPoints];
			Matrix[] BL01plus1_2;
			BL01plus1_2 = new Matrix[nGaussPoints];
			for (int j = 0; j < nGaussPoints; j++)
			{
				BL[j] = Matrix.CreateZero(6, 40);
				BL01plus1_2[j] = Matrix.CreateZero(6, 9);
			}
			//
			var ll2 = Matrix.CreateZero(24, 3);
			for (int j = 0; j < 8; j++)
			{
				for (int k = 0; k < 3; k++)
				{
					ll2[3 * j + 0, k] = tU[j][k];
					ll2[3 * j + 1, k] = tU[j][3 + k];
					ll2[3 * j + 2, k] = oVn_i[j][k];
				}
			}

			Matrix[] l_circumflex;
			l_circumflex = new Matrix[nGaussPoints];
			for (int j = 0; j < nGaussPoints; j++)
			{ l_circumflex[j] = Matrix.CreateZero(3, 3); }
			for (int j = 0; j < nGaussPoints; j++)
			{
				l_circumflex[j] = ll1[j] * ll2;
			}

			Matrix[] BL11b;
			BL11b = new Matrix[nGaussPoints];
			for (int j = 0; j < nGaussPoints; j++)
			{ BL11b[j] = Matrix.CreateZero(9, 9); }
			for (int j = 0; j < nGaussPoints; j++)
			{
				for (int k = 0; k < 3; k++)
				{
					for (int l = 0; l < 3; l++)
					{
						for (int m = 0; m < 3; m++)
						{ BL11b[j][3 * k + l, 3 * k + m] = l_circumflex[j][l, m]; }
					}
				}
			}

			Matrix[] BL11;
			BL11 = new Matrix[nGaussPoints];
			for (int j = 0; j < nGaussPoints; j++)
			{ BL11[j] = Matrix.CreateZero(6, 9); }
			for (int j = 0; j < nGaussPoints; j++)
			{
				BL11[j] = BL11a[j] * BL11b[j];
			}


			Matrix[] BL1_2;
			BL1_2 = new Matrix[nGaussPoints];
			for (int j = 0; j < nGaussPoints; j++)
			{
				BL1_2[j] = Matrix.CreateZero(6, 9);
			}
			for (int j = 0; j < nGaussPoints; j++)
			{
				BL1_2[j] = BL11[j] * BL12[j];

				for (int k = 0; k < 6; k++)
				{
					for (int l = 0; l < 9; l++)
					{
						BL01plus1_2[j][k, l] = BL1_2[j][k, l] + BL11a[j][k, l];
					}
				}

				BL[j] = BL01plus1_2[j] * BL13[j];
			}

			KL = new Matrix[nGaussPoints + 1];
			KNL = new Matrix[nGaussPoints + 1];
			kck = new double[nGaussPoints + 1][];
			BL01plus1_2tSPKvec = new double[nGaussPoints][];
			for (int j = 0; j < nGaussPoints + 1; j++)
			{

				KL[j] = Matrix.CreateZero(40, 40);
				KNL[j] = Matrix.CreateZero(40, 40);
			}

			for (int j = 0; j < nGaussPoints; j++)
			{
				var SPK_circumflex = Matrix.CreateZero(9, 9);
				for (int k = 0; k < 3; k++)
				{
					for (int l = 0; l < 3; l++)
					{
						SPK_circumflex[3 * k + l, 3 * k + l] = lastStresses[j][l];
					}
					SPK_circumflex[3 * k, 3 * k + 1] = lastStresses[j][3];
					SPK_circumflex[3 * k, 3 * k + 2] = lastStresses[j][5];
					SPK_circumflex[3 * k + 1, 3 * k + 2] = lastStresses[j][4];

					SPK_circumflex[3 * k + 1, 3 * k] = lastStresses[j][3];
					SPK_circumflex[3 * k + 2, 3 * k] = lastStresses[j][5];
					SPK_circumflex[3 * k + 2, 3 * k + 1] = lastStresses[j][4];
				}

				var BNL = BNL1[j] * BL13[j];

				BL01plus1_2tSPKvec[j] = new double[9];
				for (int k = 0; k < 9; k++)
				{
					for (int m = 0; m < 6; m++)
					{
						BL01plus1_2tSPKvec[j][k] += BL01plus1_2[j][m, k] * lastStresses[j][m];
					}
				}

				kck[j] = new double[8];
				for (int k = 0; k < 8; k++)
				{
					for (int m = 0; m < 9; m++)
					{
						kck[j][k] += ck[j][k, m] * BL01plus1_2tSPKvec[j][m];
					}
				}


				var ConsBL = Matrix.CreateZero(6, 40);
				for (int k = 0; k < 6; k++)
				{
					for (int l = 0; l < 40; l++)
					{
						for (int m = 0; m < 6; m++)
						{
							ConsBL[k, l] += materialsAtGaussPoints[j].ConstitutiveMatrix[k, m] * BL[j][m, l];
						}
					}
				}

				var S_BNL = SPK_circumflex * BNL;
				KNL[j] = BNL.Transpose() * S_BNL;
				KL[j] = BL[j].Transpose() * ConsBL;

			}

			var Kt = Matrix.CreateZero(40, 40);
			for (int j = 0; j < nGaussPoints; j++)
			{

				for (int k = 0; k < 40; k++)
				{
					for (int l = 0; l < 40; l++)
					{ Kt[k, l] += integrationCoefficient[j] * (KL[j][k, l] + KNL[j][k, l]); }
				}

				for (int l = 0; l < 8; l++)
				{
					Kt[5 * l + 3, 5 * l + 3] += integrationCoefficient[j] * kck[j][l];
					Kt[5 * l + 4, 5 * l + 4] += integrationCoefficient[j] * kck[j][l];
				}
			}

			return Kt;
		}

		private void UpdateCoordinateData(double[] localdisplacements, out double[][] tx_i)
		{
			double[][] ox_i = new double[8][]; // this should be allocated in the constructor
			for (int j = 0; j < 8; j++)
			{
				ox_i[j] = new double[] { Nodes[j].X, Nodes[j].Y, Nodes[j].Z, };
			}

			double ak;
			double bk;
			tx_i = new double[8][];
			for (int k = 0; k < 8; k++)
			{
				tx_i[k] = new double[3];
				for (int l = 0; l < 3; l++)
				{
					tx_i[k][l] = ox_i[k][l] + localdisplacements[5 * k + l];
				}
				//update tU andUvec 
				tU[k][0] = localdisplacements[5 * k + 0];
				tU[k][1] = localdisplacements[5 * k + 1];
				tU[k][2] = localdisplacements[5 * k + 2];
				ak = localdisplacements[5 * k + 3] - ak_total[k];
				ak_total[k] = localdisplacements[5 * k + 3];
				bk = localdisplacements[5 * k + 4] - bk_total[k];
				bk_total[k] = localdisplacements[5 * k + 4];
				Shell8DirectionVectorUtilities.RotateNodalDirectionVectors(ak, bk, k, tU, tUvec);
			}
		}

		// region IstructuralFiniteElement

		//public virtual IReadOnlyList<IReadOnlyList<IDofType>> GetElementDofTypes() => dofTypes;

		//IstructuralElement concerning material
		//public void ClearMaterialState()
		//{
		//	foreach (IShellMaterial m in materialsAtGaussPoints) m.ClearState();
		//}

		public void SaveConstitutiveLawState(IHaveState externalState)
		{
			foreach (IShellMaterial m in materialsAtGaussPoints) m.CreateState();

			if (logStrains && GLvec != null)
			{
				lastConvergedStrains = new double[nGaussPoints][];
				lastConvergedSmallStrains = new double[nGaussPoints][];
				for (int i = 0; i < nGaussPoints; i++)
				{
					lastConvergedStrains[i] = (double[])GLvec[i].Clone();
					lastConvergedSmallStrains[i] = (double[])smallStrainVec[i].Clone();
				}
			}

			if (externalState != null && (externalState is IHaveStateWithValues))
			{
				var s = (IHaveStateWithValues)externalState;
				if (s.StateValues.ContainsKey(TransientLiterals.TIME))
				{
					var time = s.StateValues[TransientLiterals.TIME];
					foreach (var m in materialsAtGaussPoints.Where(x => x is ITransientConstitutiveLaw).Select(x => (ITransientConstitutiveLaw)x))
					{
						m.SetCurrentTime(time);
					}
				}

			}
		}

		//public void ClearMaterialStresses()
		//{
		//	foreach (IShellMaterial m in materialsAtGaussPoints) m.ClearStresses();
		//}

		//public void ResetConstitutiveLawModified()
		//{
		//	foreach (IShellMaterial material in materialsAtGaussPoints) material.ResetModified();
		//}

		public Tuple<double[], double[]> CalculateResponse(double[] localTotalDisplacements)
		{
			UpdateCoordinateData(localTotalDisplacements, out double[][] tx_i);
			CalculateStrains(tx_i);
			for (int npoint = 0; npoint < materialsAtGaussPoints.Length; npoint++)
			{
				lastStresses[npoint] = materialsAtGaussPoints[npoint].UpdateConstitutiveMatrixAndEvaluateResponse(GLvec[npoint]);
			}

			return new Tuple<double[], double[]>(new double[123], lastStresses[materialsAtGaussPoints.Length - 1]);
		}

		//Istructural: dynamic
		//public double[] CalculateAccelerationResponseIntegral(IElementType element, IList<MassAccelerationLoad> loads)
		//{
		//	return new double[123];
		//}

		public virtual IMatrix MassMatrix()
		{
			throw new NotImplementedException();
		}

		public virtual IMatrix DampingMatrix()
		{
			throw new NotImplementedException();
		}

		public double[] CalculateResponseIntegral()
		{
			double[] Fxk;
			Fxk = UpdateResponseIntegral();
			return Fxk;
		}

		public virtual IMatrix StiffnessMatrix()
		{
			var Kt = Matrix.CreateZero(40, 40);
			if (stiffnessCase == 1)
			{
				CalculateInitialConfigurationData(out double[][] tx_i);
				CalculateStrains(tx_i);

				for (int npoint = 0; npoint < materialsAtGaussPoints.Length; npoint++)
				{
					materialsAtGaussPoints[npoint].UpdateConstitutiveMatrixAndEvaluateResponse(GLvec[npoint]);
				}

				UpdateResponseIntegral();


				Kt = UpdateKmatrices();
				stiffnessCase = 2;
				return dofEnumerator.GetTransformedMatrix(Kt);
			}
			else
			{
				Kt = UpdateKmatrices();
				return dofEnumerator.GetTransformedMatrix(Kt);
			}
		}
		public IMatrix PhysicsMatrix()
		{
			return StiffnessMatrix();
		}
		public double[] CalculateResponseIntegralForLogging(double[] localDisplacements)
			=> CalculateResponseIntegral();

		public IEnumerable<IEnumerable<double>> InterpolateElementModelQuantities(IEnumerable<IElementModelQuantity<IStructuralDofType>> quantities, IEnumerable<double[]> coordinates) =>
			throw new NotImplementedException();
		public IEnumerable<double[]> IntegrateElementModelQuantities(IEnumerable<IElementModelQuantity<IStructuralDofType>> quantities) =>
			throw new NotImplementedException();
	}
}
