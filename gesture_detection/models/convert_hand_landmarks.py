#!/usr/bin/env python3
"""Rewrite the OpenCV Zoo hand landmark model so that OpenCV 4.6 can load it."""

import argparse

import onnx
from onnx import helper, numpy_helper


def convert(model):
    """Replace operators that OpenCV 4.6 cannot import with equivalent older forms."""
    graph = model.graph
    weights = {item.name: item for item in graph.initializer}

    def value(name):
        return numpy_helper.to_array(weights[name])

    for node in graph.node:
        if node.op_type == 'Clip':  # limits as attributes instead of inputs
            low, high = (float(value(name)) for name in node.input[1:])
            del node.input[1:]
            node.attribute.extend(
                [helper.make_attribute('min', low), helper.make_attribute('max', high)])
        elif node.op_type == 'Squeeze':  # axes as an attribute instead of an input
            axes = [int(axis) for axis in value(node.input[1])]
            del node.input[1:]
            node.attribute.append(helper.make_attribute('axes', axes))
        elif node.op_type == 'Gemm':  # weights stored transposed
            name = node.input[1]
            weights[name].CopyFrom(numpy_helper.from_array(value(name).T.copy(), name))
            for attribute in node.attribute:
                if attribute.name == 'transB':
                    attribute.i = 1

    used = {name for node in graph.node for name in node.input}
    kept = [item for item in graph.initializer if item.name in used]
    del graph.initializer[:]
    graph.initializer.extend(kept)

    # The last version in which Clip and Squeeze both take attributes
    del model.opset_import[:]
    model.opset_import.append(helper.make_opsetid('', 10))
    onnx.checker.check_model(model, full_check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source')
    parser.add_argument('destination')
    args = parser.parse_args()

    model = onnx.load(args.source)
    convert(model)
    onnx.save(model, args.destination)


if __name__ == '__main__':
    main()
