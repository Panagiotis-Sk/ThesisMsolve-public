using System;
using MGroup.LinearAlgebra.Matrices;
using MGroup.MSolve.Constitutive;
using MGroup.MSolve.DataStructures;

namespace MGroup.Constitutive.Structural.Shells
{
	/// <summary>
	/// An orthotropic elastic material to be used in shell finite element formulations that take into account the
	/// Reissner Mindlin hypothesis
	/// Authors Gerasimos-Serafeim 
	/// </summary>
	public class ShellOrthotropicMaterial3D : IShellMaterial 
	{
		public double[] NormalVectorV3 { get; set; }
		public double[] TangentVectorV1 { get; set; }
		public double[] TangentVectorV2 { get; set; }

		// Orthotropic elastic constants (in material axes 1–2–3)
		public double YoungModulus11 { get; }
		public double YoungModulus22 { get; }
		public double YoungModulus33 { get; }
		public double ShearModulus12 { get; }
		public double ShearModulus13 { get; }
		public double ShearModulus23 { get; }
		public double PoissonRatio12 { get; }
		public double PoissonRatio13 { get; }
		public double PoissonRatio23 { get; }

		private bool modified; // opws sto MohrCoulomb gia to modified
		private Matrix ConsCartes;
		private double[] SPKvec = new double[6];
		private readonly GenericConstitutiveLawState currentState;

		public ShellOrthotropicMaterial3D(
			double youngModulus11, double youngModulus22, double youngModulus33,
			double shearModulus12, double shearModulus13, double shearModulus23,
			double poissonRatio12, double poissonRatio13, double poissonRatio23)
		{
			YoungModulus11 = youngModulus11;
			YoungModulus22 = youngModulus22;
			YoungModulus33 = youngModulus33;
			ShearModulus12 = shearModulus12;
			ShearModulus13 = shearModulus13;
			ShearModulus23 = shearModulus23;
			PoissonRatio12 = poissonRatio12;
			PoissonRatio13 = poissonRatio13;
			PoissonRatio23 = poissonRatio23;

			currentState = new GenericConstitutiveLawState(this, new (string, double)[]
			{
				("Stress 11", 0d),
				("Stress 22", 0d),
				("Stress 33", 0d),
				("Stress 12", 0d),
				("Stress 13", 0d),
				("Stress 23", 0d),
			});
		}

		object ICloneable.Clone() => Clone();

		public IShellMaterial Clone() => new ShellOrthotropicMaterial3D(
				YoungModulus11, YoungModulus22, YoungModulus33,
				ShearModulus12, ShearModulus13, ShearModulus23,
				PoissonRatio12, PoissonRatio13, PoissonRatio23);


		public double[] Stresses => SPKvec;

		public IMatrixView ConstitutiveMatrix
		{
			get
			{
				if (ConsCartes == null)
				{
					UpdateConstitutiveMatrixAndEvaluateResponse(new double[6]);
					ConsCartes.MatrixSymmetry = LinearAlgebra.Providers.MatrixSymmetry.Symmetric;
				}
				return ConsCartes;
			}
		}

		public GenericConstitutiveLawState CreateState() => currentState;
		IHaveState ICreateState.CreateState() => CreateState();
		public GenericConstitutiveLawState CurrentState
		{
			get => currentState;
			set { }
		}

		public bool IsCurrentStateDifferent() => modified;

		public void ResetModified()
		{
			modified = false;
		}

		public void ClearState() {}
		public void ClearStresses() { Array.Clear(SPKvec, 0, SPKvec.Length); }

		public int ID
		{
			get { throw new NotImplementedException(); }
		}

		public double[] Coordinates
		{
			get { throw new NotImplementedException();  }
			set { throw new InvalidOperationException(); }
		}

		public double[] UpdateConstitutiveMatrixAndEvaluateResponse(double[] GLvec)
		{
			if (ConsCartes == null)
			{
				CalculateConstitutiveMatrixInCartesianCoordinates(NormalVectorV3, TangentVectorV1);
			}

			// σ = C : ε
			for (int l = 0; l < 6; l++)
			{
				double sum = 0.0;
				for (int m = 0; m < 6; m++)
				{
					sum += ConsCartes[l, m] * GLvec[m];
				}
				SPKvec[l] = sum;
			}

			return SPKvec;
		}


		private void CalculateConstitutiveMatrixInCartesianCoordinates(double[] V3, double[] V1)
		{
			// 1) Compute V2 = V3 × V1 for local basis
			double[] V2 = new double[3];
			V2[0] = V3[1] * V1[2] - V3[2] * V1[1];
			V2[1] = V3[2] * V1[0] - V3[0] * V1[2];
			V2[2] = V3[0] * V1[1] - V3[1] * V1[0];

			// 2) Build local (1-2-3) orthotropic stiffness matrix ConsLocal (6×6)
			var ConsLocal = new double[6, 6];
			// Compute reciprocal Poisson's ratios:
			double nu21 = PoissonRatio12 * (YoungModulus22 / YoungModulus11);
			double nu31 = PoissonRatio13 * (YoungModulus33 / YoungModulus11);
			double nu32 = PoissonRatio23 * (YoungModulus33 / YoungModulus22);
			// Denominator for orthotropic in 3D
			double nf = PoissonRatio12 * nu21 + PoissonRatio23 * nu32 + nu31 * PoissonRatio13
						+ 2 * nu21 * nu32 * PoissonRatio13;

			// Fill normal (0,1,2) entries:
			ConsLocal[0, 0] = YoungModulus11 * (1 - PoissonRatio23 * nu32) / (1 - nf);
			ConsLocal[1, 1] = YoungModulus22 * (1 - PoissonRatio13 * nu31) / (1 - nf);
			ConsLocal[2, 2] = YoungModulus33 * (1 - PoissonRatio12 * nu21) / (1 - nf);

			ConsLocal[0, 1] = ConsLocal[1, 0]
				= YoungModulus11 * (PoissonRatio12 + nu32 * PoissonRatio13) / (1 - nf) * (YoungModulus22 / YoungModulus11);
			// Note: multiplying by E22/E11 yields YoungMod22 * (PoissonRatio12+...) / (1 - nf)
			ConsLocal[0, 2] = ConsLocal[2, 0]
				= YoungModulus11 * (PoissonRatio13 + PoissonRatio12 * PoissonRatio23) / (1 - nf) * (YoungModulus33 / YoungModulus11);
			ConsLocal[1, 2] = ConsLocal[2, 1]
				= YoungModulus22 * (PoissonRatio23 + nu21 * PoissonRatio13) / (1 - nf) * (YoungModulus33 / YoungModulus22);

			// Shear terms:
			ConsLocal[3, 3] = ShearModulus12;  // G₁₂
			ConsLocal[4, 4] = ShearModulus23;  // G₂₃
			ConsLocal[5, 5] = ShearModulus13;  // G₁₃

			// 3) Build transformation matrix T_e (6×6) from local (1,2,3) to global basis
			var T_e = new double[6, 6];
			double[] L1 = V1;  // local 1-axis
			double[] L2 = V2;  // local 2-axis
			double[] L3 = V3;  // local 3-axis

			for (int i = 0; i < 3; i++)
			{
				// normal-direction contributions:
				T_e[0, i] = L1[i] * L1[i];
				T_e[1, i] = L2[i] * L2[i];
				T_e[2, i] = L3[i] * L3[i];

				// shear-direction (engineering shear) contributions:
				T_e[3, i] = 2 * L1[i] * L2[i];  // γ₁₂
				T_e[4, i] = 2 * L2[i] * L3[i];  // γ₂₃
				T_e[5, i] = 2 * L3[i] * L1[i];  // γ₁₃

				// cross terms for second half of T_e:
				int idx = 3 + i;
				int partner = 1 + i - 3 * i * (i - 1) / 2;
				T_e[0, idx] = L1[i] * L1[partner];
				T_e[1, idx] = L2[i] * L2[partner];
				T_e[2, idx] = L3[i] * L3[partner];

				T_e[3, idx] = L1[i] * L2[partner] + L2[i] * L1[partner];
				T_e[4, idx] = L2[i] * L3[partner] + L3[i] * L2[partner];
				T_e[5, idx] = L3[i] * L1[partner] + L1[i] * L3[partner];
			}

			// 4) Compute Cons_T_e = ConsLocal × T_e^T (size 6×6)
			var Cons_T_e = new double[6, 6];
			for (int i = 0; i < 6; i++)
			{
				for (int k = 0; k < 6; k++)
				{
					double sum = 0.0;
					for (int l = 0; l < 6; l++)
					{
						sum += ConsLocal[i, l] * T_e[l, k];
					}
					Cons_T_e[i, k] = sum;
				}
			}

			// 5) Compute global constitutive matrix ConsCartes = T_e^T × Cons_T_e
			ConsCartes = Matrix.CreateZero(6, 6);
			ConsCartes.MatrixSymmetry = LinearAlgebra.Providers.MatrixSymmetry.Symmetric;

			for (int i = 0; i < 6; i++)
			{
				for (int k = 0; k < 6; k++)
				{
					double sum = 0.0;
					for (int l = 0; l < 6; l++)
					{
						sum += T_e[l, i] * Cons_T_e[l, k];
					}
					ConsCartes[i, k] = sum;
				}
			}
			modified = true;
		}
	}
}
