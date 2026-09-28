using MGroup.Constitutive.Structural;
using MGroup.Constitutive.Structural.Continuum;
using MGroup.FEM.Structural.Continuum;
using MGroup.FEM.Structural.Line;
using MGroup.MSolve.Discretization.Entities;
using MGroup.MSolve.Numerics.Integration.Quadratures;
using MGroup.MSolve.Numerics.Interpolation;
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace MGroup.Stochastic.Tests.SupportiveClasses
{
    internal class ConstraintsBuilder
    {
        
        private Model model { get; set; }
        public ConstraintsBuilder(Model model) 
        {
            this.model = model;
        }

        public void ApplyConstraintsAtNodes(int node1Id, int node2ID, List<(StructuralDof dof1, StructuralDof dof2, double penalty1, double penalty2)> constraints)
        {
            int maxNodeIDinModel = model.NodesDictionary.Keys.Max();
            int maxElementIDinModel = model.ElementsDictionary.Keys.Max();

            var dummyNode = new Node(maxNodeIDinModel+1, 0, 0, 0);
            model.NodesDictionary.Add(dummyNode.ID, dummyNode);

            var nodeSet = new Node[3] { (Node)model.GetNode(node1Id), (Node)model.GetNode(node2ID), dummyNode };

            var element = new NodalCostraints(nodeSet, constraints)
            {
                ID = maxElementIDinModel + 1
            };

            model.ElementsDictionary.Add(element.ID, element);
            model.SubdomainsDictionary[0].Elements.Add(element);
        }
          
    }
}
