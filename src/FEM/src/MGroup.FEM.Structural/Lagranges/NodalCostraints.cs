using System;
using System.Collections.Generic;
using MGroup.Constitutive.Structural;
using MGroup.LinearAlgebra.Matrices;
using MGroup.MSolve.Discretization;
using MGroup.MSolve.Discretization.Dofs;
using MGroup.MSolve.Discretization.Entities;
using MGroup.MSolve.Discretization.BoundaryConditions;
using MGroup.MSolve.DataStructures;

namespace MGroup.FEM.Structural.Line
{
	public class NodalCostraints : IStructuralElementType
	{
		private static readonly IDofType[] nodalDOFTypes = new IDofType[3] { StructuralDof.TranslationX, StructuralDof.TranslationY, StructuralDof.TranslationZ };
		private static readonly IDofType[][] dofs = new IDofType[][] { nodalDOFTypes, nodalDOFTypes, nodalDOFTypes };
		//private readonly double youngModulus;
		private List<(StructuralDof dof1, StructuralDof dof2, double penalty1, double penalty2)> constraints { get; set; }
		private IElementDofEnumerator dofEnumerator = new GenericDofEnumerator();



		public NodalCostraints(IReadOnlyList<INode> nodes, List<(StructuralDof dof1, StructuralDof dof2, double penalty1, double penalty2)> constraints)
		{
			//this.youngModulus = youngModulus;
			Nodes = nodes;
			this.constraints = constraints;
		}



		public CellType CellType { get; } = CellType.Line2;

		public IElementDofEnumerator DofEnumerator
		{
			get { return dofEnumerator; }
			set { dofEnumerator = value; }
		}

		#region IElementType Members

		public int ID { get; set; }
		public int SubdomainID { get; set; }
		public IReadOnlyList<INode> Nodes { get; }

		public ElementDimensions ElementDimensions => ElementDimensions.TwoD;

		public IReadOnlyList<IReadOnlyList<IDofType>> GetElementDofTypes() => dofs;

		public IReadOnlyList<INode> GetNodesForMatrixAssembly() => Nodes;

		public IMatrix StiffnessMatrix()
		{
			var stiffnessMatrix = new double[9, 9];

			int implementedConstraints = 0;
			foreach ((StructuralDof dof1, StructuralDof dof2, double penalty1, double penalty2) in constraints)
			{
				int position1 = GetOrderOfStructuralDof(dof1);
				int position2 = GetOrderOfStructuralDof(dof2);

				stiffnessMatrix[6+ implementedConstraints, position1] = penalty1;
				stiffnessMatrix[6 + implementedConstraints, 3+position2] = penalty2;
				stiffnessMatrix[ position1, 6 + implementedConstraints] = -penalty1;
				stiffnessMatrix[3 + position2, 6 + implementedConstraints] = -penalty2;

				implementedConstraints++;
			}

			return 
				Matrix.CreateFromArray(stiffnessMatrix);
		}


		private int GetOrderOfStructuralDof(StructuralDof doftype)
		{
			if(doftype == StructuralDof.TranslationX) { return 0; }
			else if (doftype == StructuralDof.TranslationY) { return 1; }
			else if (doftype == StructuralDof.TranslationZ) { return 2; }
			else { throw new NotImplementedException(); }
		}

		public IMatrix PhysicsMatrix()
		{
			return StiffnessMatrix();
		}
		public IMatrix MassMatrix()
		{
			return Matrix.CreateZero(9,9);
		}

		public IMatrix DampingMatrix()
		{
			return Matrix.CreateZero(9, 9);
		}

		private double[] CalculateResponseIntegral(double[] localdDisplacements)
		{
			if (localdDisplacements != null)
			{
				IMatrix stiffness = StiffnessMatrix();
				return stiffness.Multiply(localdDisplacements);
			}
			else
			{
				return null;
			}
		}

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

		public double[] CalculateResponseIntegralForLogging(double[] localDisplacements)
		{
			return CalculateResponseIntegral();
		}


		//public double[] CalculateAccelerationResponseIntegral(IElementType element, IList<MassAccelerationLoad> loads)
		//{
		//	var accelerations = new double[4];
		//	IMatrix massMatrix = MassMatrix(element);

		//	int index = 0;
		//	foreach (MassAccelerationLoad load in loads)
		//		foreach (IDofType[] nodalDOFTypes in dofs)
		//			foreach (IDofType dofType in nodalDOFTypes)
		//			{
		//				if (dofType == load.DOF) accelerations[index] += load.Amount;
		//				index++;
		//			}

		//	return massMatrix.Multiply(accelerations);
		//}

		public void SaveConstitutiveLawState(IHaveState externalState) { }

		#endregion

		#region IFiniteElement Members


		public bool ConstitutiveLawModified => false;

		public void ResetConstitutiveLawModified() { }

		#endregion

		#region IFiniteElement Members

		public void ClearConstitutiveLawState() { }

		public void ClearConstitutiveLawStresses() => throw new NotImplementedException();

		#endregion

		public IEnumerable<IEnumerable<double>> InterpolateElementModelQuantities(IEnumerable<IElementModelQuantity<IStructuralDofType>> quantities, IEnumerable<double[]> coordinates) =>
			throw new NotImplementedException();
		public IEnumerable<double[]> IntegrateElementModelQuantities(IEnumerable<IElementModelQuantity<IStructuralDofType>> quantities) =>
			throw new NotImplementedException();
	}
}
