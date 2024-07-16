using System.Collections.Generic;
using MGroup.MSolve.Discretization.Entities;
using MGroup.Constitutive.Structural.BoundaryConditions;
using MGroup.Constitutive.Structural;
using MGroup.FEM.Structural.Line;
using MGroup.Constitutive.Structural.Line;
using Xunit;
using System;
using ISAAR.MSolve.FEM.Elements;
using MGroup.Constitutive.Structural.Continuum;
using MGroup.MSolve.Numerics.Integration.Quadratures;
using Microsoft.VisualBasic;

namespace MGroup.FEM.Structural.Tests.ExampleModels
{
	public class PlateExampleMohrTriExample
	{
        public static int NodeIdToLog { get; set; }
        [Fact]
        public void RunTest()
        {
            var model = CreateModel();            
        }

        public static readonly double expected_solution_node2_TranslationX = 120.1108698752;
		public static Model CreateModel()
		{
            // Parameters
            double L1 = 2; // Length in the first dimension
            double L2 = 2;  // Length in the second dimension
            int n1 = 2;       // Number of elements in the first dimension
            int n2 = 2;       // Number of elements in the second dimension
            double E = 3.4;
            double ni = 0.35;
            double thickness = 0.01;



            // Generate mesh
            (double[,] nodes1, int[,] elementsNodesAndConnectivity) = GenerateMesh(L1, L2, n1, n2);

            // Get constrained nodes
            List<int> leftNodes = GetConstrainedNodes(L1, L2, n1, n2, constraintsCase.left);
            List<int> rightNodes = GetConstrainedNodes(L1, L2, n1, n2, constraintsCase.right);

            // Union of left and right nodes, omitting duplicates
            HashSet<int> constrainedNodes = new HashSet<int>(leftNodes);
            constrainedNodes.UnionWith(rightNodes);

            //Get loaded node for even mesh
            int centralNode = GetCentralNode(n1, n2);
            NodeIdToLog  = centralNode;


            var model = new Model();

			model.SubdomainsDictionary.Add(key: 0, new Subdomain(id: 0));

            for (int i = 0; i < nodes1.GetLength(0); i++)
            {
                var node = new Node(id: i, x: nodes1[i, 0], y: nodes1[i, 1], z: 0.0);
                model.NodesDictionary.Add(node.ID, node);
            }

            for (int i = 0; i < elementsNodesAndConnectivity.GetLength(0); i++)
            {
                List<INode> elementNodes = new List<INode>();
                for (int j = 0; j < elementsNodesAndConnectivity.GetLength(1) ; j++)
                {
                    elementNodes.Add(model.NodesDictionary[elementsNodesAndConnectivity[i, j]]);
                }

                var element = new MohrTri6(elementNodes, new ElasticMaterial3D(E, ni), thickness, TriangleQuadratureSymmetricGaussian.Order2Points3)
                { ID = i };

                model.ElementsDictionary.Add(element.ID, element);
                model.SubdomainsDictionary[0].Elements.Add(element);
            }

            var loads = new[]
                {
                    new NodalLoad(model.NodesDictionary[centralNode], StructuralDof.TranslationZ, amount: -0.0005d)
                };

            var BCs = new List<NodalDisplacement>();

            foreach (var constrainedNodeId in constrainedNodes)
            {
                BCs.Add(new NodalDisplacement(model.NodesDictionary[constrainedNodeId], StructuralDof.TranslationX, amount: 0d));
                BCs.Add(new NodalDisplacement(model.NodesDictionary[constrainedNodeId], StructuralDof.TranslationY, amount: 0d));
                BCs.Add(new NodalDisplacement(model.NodesDictionary[constrainedNodeId], StructuralDof.TranslationZ, amount: 0d));
            }

            model.BoundaryConditions.Add(new StructuralBoundaryConditionSet(BCs, loads));
            
			return model;
		}

        static (double[,], int[,]) GenerateMesh(double L1, double L2, int n1, int n2)
        {
            int numNodesX = 2 * n1 + 1;
            int numNodesY = 2 * n2 + 1;
            int numNodes = numNodesX * numNodesY;
            int numElements =  n1 * n2 * 2;

            double dx = L1 / n1;
            double dy = L2 / n2;

            double[,] nodes = new double[numNodes, 2];
            int[,] elements = new int[numElements, 6];

            // Generate nodes
            for (int j = 0; j < numNodesY; j++)
            {
                for (int i = 0; i < numNodesX; i++)
                {
                    int id = j * numNodesX + i;
                    nodes[id, 0] = i * (dx / 2);
                    nodes[id, 1] = j * (dy / 2);
                }
            }

            // Generate elements
            int elementID = 0;
            for (int j = 0; j < n2; j++)
            {
                for (int i = 0; i < n1; i++)
                {
                    // Bottom-left element
                    int n0 = j * 2 * numNodesX + i * 2;
                    elements[elementID, 0] = n0;
                    elements[elementID, 1] = n0 + 2;
                    elements[elementID, 2] = n0 + 2 * numNodesX;
                    elements[elementID, 3] = n0 + 1;
                    elements[elementID, 4] = n0 + 1 + numNodesX; // it should be n0 + 1 + numNodesX
                    elements[elementID, 5] = n0 + numNodesX;
                    elementID++;

                    // Top-right element
                    elements[elementID, 0] = n0 + 2;
                    elements[elementID, 1] = n0 + 2 * numNodesX + 2;
                    elements[elementID, 2] = n0 + 2 * numNodesX;
                    elements[elementID, 3] = n0 + 2 + numNodesX;
                    elements[elementID, 4] = n0 + 1 + 2 * numNodesX;
                    elements[elementID, 5] = n0 + 1 + numNodesX;
                    elementID++;
                }
            }

            return (nodes, elements);
        }

        static List<int> GetConstrainedNodes(double L1, double L2, int n1, int n2, constraintsCase constraint)
        {
            int numNodesX = 2 * n1 + 1;
            int numNodesY = 2 * n2 + 1;
            List<int> constrainedNodes = new List<int>();

            switch (constraint)
            {
                case constraintsCase.left:
                    for (int j = 0; j < numNodesY; j++)
                    {
                        constrainedNodes.Add(j * numNodesX);
                    }
                    break;

                case constraintsCase.right:
                    for (int j = 0; j < numNodesY; j++)
                    {
                        constrainedNodes.Add(j * numNodesX + (numNodesX - 1));
                    }
                    break;

                case constraintsCase.top:
                    for (int i = 0; i < numNodesX; i++)
                    {
                        constrainedNodes.Add((numNodesY - 1) * numNodesX + i);
                    }
                    break;

                case constraintsCase.bottom:
                    for (int i = 0; i < numNodesX; i++)
                    {
                        constrainedNodes.Add(i);
                    }
                    break;
            }

            return constrainedNodes;
        }

        public enum constraintsCase
        {
            left,
            right,
            top,
            bottom
        }

        static int GetCentralNode(int n1, int n2)
        {
            if (n1 % 2 != 0 || n2 % 2 != 0)
            {
                throw new ArgumentException("n1 and n2 must be even to have a central node.");
            }

            int numNodesX = 2 * n1 + 1;
            int numNodesY = 2 * n2 + 1;
            int centerX = numNodesX / 2;
            int centerY = numNodesY / 2;

            return centerY * numNodesX + centerX;
        }
    }
}
