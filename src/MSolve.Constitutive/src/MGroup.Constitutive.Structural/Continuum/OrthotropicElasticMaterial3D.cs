using System;

using MGroup.LinearAlgebra.Matrices;
using MGroup.LinearAlgebra.Providers;
using MGroup.MSolve.Constitutive;
using MGroup.MSolve.DataStructures;

namespace MGroup.Constitutive.Structural.Continuum
{
	/// <summary>
	/// It is an implementation of a linear elastic isotropic constitutive law for 3D finite elements.
	/// </summary>
	public class OrthotropicElasticMaterial3D : IIsotropicContinuumMaterial3D
	{
		private const string STRESS_X = "Stress X";
		private const string STRESS_Y = "Stress Y";
		private const string STRESS_Z = "Stress Z";
		private const string STRESS_XY = "Stress XY";
		private const string STRESS_XZ = "Stress XZ";
		private const string STRESS_YZ = "Stress YZ";

		//private readonly double[] strains = new double[6];
		private readonly double[] stresses = new double[6];
		private Matrix constitutiveMatrix = null;
		private Matrix constitutiveMatrixCartesian = null;
		public double YoungModulus11 { get; }
		public double YoungModulus22 { get; }
		public double YoungModulus33 { get; }
		public double ShearModulus12 { get; }
		public double ShearModulus13 { get; }
		public double ShearModulus23 { get; }
		public double PoissonRatio12 { get; }
		public double PoissonRatio13 { get; }
		public double PoissonRatio23 { get; }
		public double[] OrthotropyAxis1 { get; }
		public double[] OrthotropyAxis2 { get; }
		public double[] OrthotropyAxis3 { get; }
		public double[] ParentElementAxis1 { get; set; }
		public double[] ParentElementAxis2 { get; set; }
		public double[] ParentElementAxis3 { get; set; }
		//public double[] Coordinates { get; set; }
		private readonly double[] incrementalStrains = new double[6];
		private double[] stressesNew = new double[6];
		private GenericConstitutiveLawState currentState;

		public OrthotropicElasticMaterial3D(double youngModulus11, double youngModulus22, double youngModulus33, double shearModulus12, double shearModulus13, double shearModulus23, double poissonRatio12, double poissonRatio13, double poissonRatio23, double[] orthotropyAxis1 = null, double[] orthotropyAxis2 = null)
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
			if (orthotropyAxis1 == null || orthotropyAxis2 == null)
			{
				OrthotropyAxis1 = new double[] { 1, 0, 0 };
				OrthotropyAxis2 = new double[] { 0, 1, 0 };
			}
			else
			{
				OrthotropyAxis1 = orthotropyAxis1;
				OrthotropyAxis2 = orthotropyAxis2;
			}
			currentState = new GenericConstitutiveLawState(this, new[]
			{
				(STRESS_X, 0d),
				(STRESS_Y, 0d),
				(STRESS_Z, 0d),
				(STRESS_XY, 0d),
				(STRESS_XZ, 0d),
				(STRESS_YZ, 0d),
			});
			OrthotropyAxis1.ScaleIntoThis(1 / OrthotropyAxis1.Norm2());
			OrthotropyAxis2.ScaleIntoThis(1 / OrthotropyAxis2.Norm2());
			OrthotropyAxis3 = OrthotropyAxis1.CrossProduct(OrthotropyAxis2);
		}

		private Matrix GetConstitutiveMatrix()
		{
			var afE = Matrix.CreateZero(6, 6);
			afE.MatrixSymmetry = MatrixSymmetry.Symmetric;
			var PoissonRatio21 = PoissonRatio12 * YoungModulus22 / YoungModulus11;
			var PoissonRatio31 = PoissonRatio13 * YoungModulus33 / YoungModulus11;
			var PoissonRatio32 = PoissonRatio23 * YoungModulus33 / YoungModulus22;
			var nf = PoissonRatio12 * PoissonRatio21 + PoissonRatio23 * PoissonRatio32 + PoissonRatio31 * PoissonRatio13 + 2 * PoissonRatio21 * PoissonRatio32 * PoissonRatio13;
			afE[0, 0] = YoungModulus11 * (1 - PoissonRatio23 * PoissonRatio32) / (1 - nf);
			afE[0, 1] = YoungModulus22 * (PoissonRatio12 + PoissonRatio32 * PoissonRatio13) / (1 - nf);
			afE[0, 2] = YoungModulus33 * (PoissonRatio13 + PoissonRatio12 * PoissonRatio23) / (1 - nf);
			afE[1, 0] = afE[0, 1];
			afE[1, 1] = YoungModulus22 * (1 - PoissonRatio13 * PoissonRatio31) / (1 - nf);
			afE[1, 2] = YoungModulus33 * (PoissonRatio23 + PoissonRatio21 * PoissonRatio13) / (1 - nf);
			afE[2, 0] = afE[0, 2];
			afE[2, 1] = afE[1, 2];
			afE[2, 2] = YoungModulus33 * (1 - PoissonRatio12 * PoissonRatio21) / (1 - nf); ;
			afE[3, 3] = ShearModulus12;
			afE[4, 4] = ShearModulus23;
			afE[5, 5] = ShearModulus13;

			return afE;
		}

		private void CalculateConstituveMatrixInCartesianCoordinates()
		{
			var constitutiveMatrixCartesianTemp = Matrix.CreateZero(6, 6);
			constitutiveMatrixCartesianTemp.MatrixSymmetry = LinearAlgebra.Providers.MatrixSymmetry.Symmetric;
			double[,] Cons = new double[6, 6];
			double[,] Cons_T_e = new double[6, 6];

			double[,] T_e = new double[6, 6];
			for (int i = 0; i < 3; i++)
			{
				T_e[0, i] = (OrthotropyAxis1[i] * OrthotropyAxis1[i]);
				T_e[1, i] = (OrthotropyAxis2[i] * OrthotropyAxis2[i]);
				T_e[2, i] = (OrthotropyAxis3[i] * OrthotropyAxis3[i]);

				T_e[3, i] = (2 * OrthotropyAxis1[i] * OrthotropyAxis2[i]);
				T_e[4, i] = (2 * OrthotropyAxis2[i] * OrthotropyAxis3[i]);
				T_e[5, i] = (2 * OrthotropyAxis3[i] * OrthotropyAxis1[i]);

				T_e[0, 3 + i] = (OrthotropyAxis1[i] * OrthotropyAxis1[1 + i - 3 * i * (i - 1) / 2]);
				T_e[1, 3 + i] = (OrthotropyAxis2[i] * OrthotropyAxis2[1 + i - 3 * i * (i - 1) / 2]);
				T_e[2, 3 + i] = (OrthotropyAxis3[i] * OrthotropyAxis3[1 + i - 3 * i * (i - 1) / 2]);

				T_e[3, 3 + i] = (OrthotropyAxis1[i] * OrthotropyAxis2[1 + i - 3 * i * (i - 1) / 2] + OrthotropyAxis2[i] * OrthotropyAxis1[1 + i - 3 * i * (i - 1) / 2]);
				T_e[4, 3 + i] = (OrthotropyAxis2[i] * OrthotropyAxis3[1 + i - 3 * i * (i - 1) / 2] + OrthotropyAxis3[i] * OrthotropyAxis2[1 + i - 3 * i * (i - 1) / 2]);
				T_e[5, 3 + i] = (OrthotropyAxis3[i] * OrthotropyAxis1[1 + i - 3 * i * (i - 1) / 2] + OrthotropyAxis1[i] * OrthotropyAxis3[1 + i - 3 * i * (i - 1) / 2]);
			}

			// multiplication [Te']*[cons]*[Te];

			for (int i = 0; i < 6; i++) //TODO use LinearAlgebra operations
			{
				for (int k = 0; k < 6; k++)
				{
					Cons_T_e[i, k] = 0;
					for (int l = 0; l < 6; l++)
					{ Cons_T_e[i, k] += constitutiveMatrix[i, l] * T_e[l, k]; }
				}
			}

			for (int i = 0; i < 6; i++)
			{
				for (int k = 0; k < 6; k++)
				{
					constitutiveMatrixCartesianTemp[i, k] = 0;
					for (int l = 0; l < 6; l++)
					{ constitutiveMatrixCartesianTemp[i, k] += T_e[l, i] * Cons_T_e[l, k]; }
				}
			}

			constitutiveMatrixCartesian = Matrix.CreateZero(6, 6);
			constitutiveMatrixCartesian.MatrixSymmetry = LinearAlgebra.Providers.MatrixSymmetry.Symmetric;

			if (ParentElementAxis1 == null || ParentElementAxis2 == null || ParentElementAxis3 == null)
			{
				constitutiveMatrixCartesian = constitutiveMatrixCartesianTemp.Copy();
			}
			else
			{ 
				T_e = new double[6, 6];
				for (int i = 0; i < 3; i++)
				{
					T_e[0, i] = (ParentElementAxis1[i] * ParentElementAxis1[i]);
					T_e[1, i] = (ParentElementAxis2[i] * ParentElementAxis2[i]);
					T_e[2, i] = (ParentElementAxis3[i] * ParentElementAxis3[i]);

					T_e[3, i] = (2 * ParentElementAxis1[i] * ParentElementAxis2[i]);
					T_e[4, i] = (2 * ParentElementAxis2[i] * ParentElementAxis3[i]);
					T_e[5, i] = (2 * ParentElementAxis3[i] * ParentElementAxis1[i]);

					T_e[0, 3 + i] = (ParentElementAxis1[i] * ParentElementAxis1[1 + i - 3 * i * (i - 1) / 2]);
					T_e[1, 3 + i] = (ParentElementAxis2[i] * ParentElementAxis2[1 + i - 3 * i * (i - 1) / 2]);
					T_e[2, 3 + i] = (ParentElementAxis3[i] * ParentElementAxis3[1 + i - 3 * i * (i - 1) / 2]);

					T_e[3, 3 + i] = (ParentElementAxis1[i] * ParentElementAxis2[1 + i - 3 * i * (i - 1) / 2] + ParentElementAxis2[i] * ParentElementAxis1[1 + i - 3 * i * (i - 1) / 2]);
					T_e[4, 3 + i] = (ParentElementAxis2[i] * ParentElementAxis3[1 + i - 3 * i * (i - 1) / 2] + ParentElementAxis3[i] * ParentElementAxis2[1 + i - 3 * i * (i - 1) / 2]);
					T_e[5, 3 + i] = (ParentElementAxis3[i] * ParentElementAxis1[1 + i - 3 * i * (i - 1) / 2] + ParentElementAxis1[i] * ParentElementAxis3[1 + i - 3 * i * (i - 1) / 2]);
				}

				for (int i = 0; i < 6; i++) //TODO use LinearAlgebra operations
				{
					for (int k = 0; k < 6; k++)
					{
						Cons_T_e[i, k] = 0;
						for (int l = 0; l < 6; l++)
						{ Cons_T_e[i, k] += constitutiveMatrixCartesianTemp[i, l] * T_e[l, k]; }
					}
				}

				for (int i = 0; i < 6; i++)
				{
					for (int k = 0; k < 6; k++)
					{
						constitutiveMatrixCartesian[i, k] = 0;
						for (int l = 0; l < 6; l++)
						{ constitutiveMatrixCartesian[i, k] += T_e[l, i] * Cons_T_e[l, k]; }
					}
				}
			}
		}

		private void CalculateNextStressStrainPoint()
		{
			var stressesElastic = new double[6];
			for (int i = 0; i < 6; i++)
			{
				stressesElastic[i] = this.stresses[i];
				for (int j = 0; j < 6; j++)
					stressesElastic[i] += this.constitutiveMatrixCartesian[i, j] * this.incrementalStrains[j];
			}

			this.stressesNew = stressesElastic;
		}

		#region IFiniteElementMaterial Members

		/// <summary>
		/// Returns the ID of the material class indicating a specific material law implementation.
		/// </summary>
		public int ID => 1;

		/// <summary>
		/// Returns a boolean indicating if the constitutive matrix of the material has changed for the current iteratively update 
		/// of the deformation state.
		/// </summary>
		public bool IsCurrentStateDifferent() => false;

		/// <summary>
		/// Resets the boolean that indicates if the constitutive matrix of the material has changed for the current iteratively update 
		/// of the deformation state.
		/// </summary>
		public void ResetModified() { }

		#endregion

		#region IFiniteElementMaterial3D Members
		/// <summary>
		/// Returns the stresses of this material for the current strain state.
		/// </summary>
		public double[] Stresses => stressesNew;

		/// <summary>
		/// Returns the constitutive matrix of the material for the current strain state
		/// </summary>
		public IMatrixView ConstitutiveMatrix
		{
			get
			{
				if (constitutiveMatrixCartesian == null) UpdateConstitutiveMatrixAndEvaluateResponse(new double[6]);
				return constitutiveMatrixCartesian;
			}
		}

		/// <summary>
		/// Updates the material state for a given new strain point.
		/// </summary>
		/// <param name="Delta">The given strain point.</param>
		public double[] UpdateConstitutiveMatrixAndEvaluateResponse(double[] strainsIncrement)
		{
			//throw new NotImplementedException();
			this.incrementalStrains.CopyFrom(strainsIncrement);
			constitutiveMatrix = GetConstitutiveMatrix();
			CalculateConstituveMatrixInCartesianCoordinates();
			this.CalculateNextStressStrainPoint();

			return stressesNew;
		}

		/// <summary>
		/// Clears the saved stress strain point connected to the last converged analysis step.
		/// Currently not a valid operation.
		/// </summary>
		public void ClearState()
		{
			//constitutiveMatrix.Clear();
			incrementalStrains.Clear();
			stresses.Clear();
			stressesNew.Clear();
		}

		/// <summary>
		/// Saves the current stress strain state of the material (after convergence of the iterative solution process
		/// for a given loading step).
		/// </summary>
		public GenericConstitutiveLawState CreateState()
		{
			stresses.CopyFrom(stressesNew);
			currentState = new GenericConstitutiveLawState(this, new[]
			{
				(STRESS_X, stresses[0]),
				(STRESS_Y, stresses[1]),
				(STRESS_Z, stresses[2]),
				(STRESS_XY, stresses[3]),
				(STRESS_XZ, stresses[4]),
				(STRESS_YZ, stresses[5]),
			});

			return currentState;
		}
		IHaveState ICreateState.CreateState() => CreateState();
		public GenericConstitutiveLawState CurrentState
		{
			get => currentState;
			set
			{
				currentState = value;
				stresses[0] = currentState.StateValues[STRESS_X];
				stresses[1] = currentState.StateValues[STRESS_Y];
				stresses[2] = currentState.StateValues[STRESS_Z];
				stresses[3] = currentState.StateValues[STRESS_XY];
				stresses[4] = currentState.StateValues[STRESS_XZ];
				stresses[5] = currentState.StateValues[STRESS_YZ];
			}
		}

		/// <summary>
		/// Clears stresses.
		/// </summary>
		public void ClearStresses()
		{
			stresses.Clear();
			stressesNew.Clear();
		}

		#endregion

		#region ICloneable Members
		/// <summary>
		/// Creates a clone of material object with the same parameters.
		/// </summary>
		/// <returns>The created material clone</returns>
		object ICloneable.Clone() => Clone();

		/// <summary>
		/// Creates a clone of material object with the same parameters.
		/// </summary>
		/// <returns>The created material clone</returns>
		public OrthotropicElasticMaterial3D Clone() => new OrthotropicElasticMaterial3D(YoungModulus11, YoungModulus22, YoungModulus33, ShearModulus12, ShearModulus13, ShearModulus23, PoissonRatio12, PoissonRatio13, PoissonRatio23, OrthotropyAxis1, OrthotropyAxis2);

		#endregion

	}

}
