"""Print an ONNX model's inputs, outputs and operations."""
import sys

import onnx

model = onnx.load(sys.argv[1])
shape = lambda t: [d.dim_value or d.dim_param for d in t.type.tensor_type.shape.dim]
for t in model.graph.input:
    print("input ", t.name, shape(t))
for t in model.graph.output:
    print("output", t.name, shape(t))
print("operations:", sorted({n.op_type for n in model.graph.node}))
