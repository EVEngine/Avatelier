"""Export the released HairDeck image DiT for EVEngine, plus FP32 parity fixtures."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
import onnx
from onnx import helper, numpy_helper
import torch


def lower(model):
    # Torch unpacks the leading [key, value] dimension with Split + Squeeze.
    # Keep Gemm intact. Also avoid GLSL pow(negative, 2), which is undefined.
    graph = model.graph
    # Cast materializes device data on the host. Only alias casts whose source
    # and destination types are both proven FP32 by ONNX shape inference.
    inferred = onnx.shape_inference.infer_shapes(model).graph
    fp32 = {v.name for v in (*inferred.input, *inferred.value_info)
            if v.type.tensor_type.elem_type == onnx.TensorProto.FLOAT}
    del inferred
    values = {n.output[0]: numpy_helper.to_array(n.attribute[0].t)
              for n in graph.node if n.op_type == "Constant" and n.attribute[0].HasField("t")}
    nodes = []
    for n in graph.node:
        if (n.op_type == "Cast" and n.input[0] in fp32 and
                any(a.name == "to" and a.i == onnx.TensorProto.FLOAT for a in n.attribute)):
            nodes.append(helper.make_node("Identity", list(n.input), list(n.output)))
        elif n.op_type == "Split":
            axis = next((a.i for a in n.attribute if a.name == "axis"), 0)
            if axis != 0 or not np.array_equal(values.get(n.input[1]), [1] * len(n.output)):
                raise ValueError(f"Unexpected key/value split at {n.name}")
            for i, out in enumerate(n.output):
                idx = out + "_index"
                graph.initializer.append(numpy_helper.from_array(np.array([i], np.int64), idx))
                nodes.append(helper.make_node("Gather", [n.input[0], idx], [out], axis=0))
        elif n.op_type == "Pow" and np.array_equal(values.get(n.input[1]), 2):
            nodes.append(helper.make_node("Mul", [n.input[0]] * 2, list(n.output)))
        else:
            nodes.append(n)
    del graph.node[:]
    graph.node.extend(nodes)
    print("Native Gemm nodes", sum(n.op_type == "Gemm" for n in nodes))
    onnx.checker.check_model(model)


def export(folder, name, module, inputs, reference=None):
    path = folder / (name + ".onnx")
    args = tuple(inputs.values())
    for key, value in inputs.items():
        value.numpy().tofile(folder / f"{name}.{key}.bin")
    if reference is None:
        reference = module(*args)
    reference.numpy().tofile(folder / f"{name}.ref")
    torch.onnx.export(module, args, str(path), input_names=list(inputs), output_names=["y"],
                      opset_version=16, dynamo=False)
    model = onnx.load(path)
    lower(model)
    onnx.save(model, path)


class HeadAttention(torch.nn.Module):
    """Project into head-major tensors so EVEngine avoids host transposes."""

    def __init__(self, attention, context=None):
        super().__init__()
        h = attention.h
        width = attention.q.out_features // h
        self.qn = attention.qn
        self.register_buffer("query", attention.q.weight.view(h, width, -1).transpose(1, 2).contiguous())
        self.register_buffer("out", attention.o.weight.T.reshape(h, width, -1).contiguous())
        self.register_buffer("bias", attention.o.bias.detach())
        if context is None:
            self.kn = attention.kn
            k, v = attention.kv.weight.view(2, h, width, -1).transpose(2, 3)
            self.register_buffer("key", k.transpose(1, 2).contiguous())
            self.register_buffer("identity", torch.eye(192))
            self.register_buffer("zero", torch.zeros(192))
            self.register_buffer("value", v.contiguous())
        else:
            # The CLI only samples the learned null condition. Its K/V projections
            # are independent of both the random seed and the Euler timestep.
            k, v = attention.kv(context).view(-1, 2, h, width).permute(1, 2, 0, 3)
            self.register_buffer("key", attention.kn(k).transpose(1, 2).contiguous())
            self.register_buffer("value", v.contiguous())
        self.scale = width ** -0.25

    def forward(self, x, ctx=None):
        q = self.qn(x @ self.query)
        if ctx is None:
            # Gemm(transA=1) stays on device. Project K in transposed layout
            # and reduce the channel axis there, avoiding a CPU Transpose.
            xt = torch.addmm(self.zero, x.squeeze(0).T, self.identity)
            kt = self.key @ xt
            kt = kt * torch.rsqrt((kt * kt).mean(1, keepdim=True) + self.kn.eps) * self.kn.w[:, None]
            v = x @ self.value
        else:
            kt, v = self.key, self.value
        prob = torch.softmax((q * self.scale) @ (kt * self.scale), dim=-1)
        return ((prob @ v) @ self.out).sum(0, keepdim=True) + self.bias


class RowLinear(torch.nn.Module):
    """Flatten the single sequence so ONNX Gemm includes the bias in its store."""

    def __init__(self, linear):
        super().__init__()
        self.register_buffer("weight", linear.weight.T.contiguous())
        self.register_buffer("bias", linear.bias.detach())

    def forward(self, x):
        return torch.addmm(self.bias, x.squeeze(0), self.weight)[None]


class Unconditional(torch.nn.Module):
    """Bind the same learned context for pooled conditioning and cached attention."""

    def __init__(self, model):
        super().__init__()
        self.model = model

    def forward(self, x, t):
        return self.model(x, t, self.model.null_ctx[None])


class DecoderBlock(torch.nn.Module):
    """Keep card attention in [batch, head, point, channel] layout."""

    def __init__(self, block):
        super().__init__()
        self.ada, self.n1, self.n2, self.mlp = block.ada, block.n1, block.n2, block.mlp
        heads = block.h
        width = block.o.in_features // heads
        weights = block.qkv.weight.view(3, heads, width, -1).transpose(2, 3)
        biases = block.qkv.bias.view(3, heads, 1, width)
        for name, w, b in zip(("q", "k", "v"), weights, biases):
            self.register_buffer(name, w.contiguous())
            self.register_buffer(name + "_bias", b.contiguous())
        self.register_buffer("out", block.o.weight.T.reshape(heads, width, -1).contiguous())
        self.register_buffer("bias", block.o.bias.detach())
        self.scale = width ** -0.25

    def forward(self, x, c, mask):
        s1, sc1, g1, s2, sc2, g2 = self.ada(torch.nn.functional.silu(c))[:, None].chunk(6, -1)
        h = (self.n1(x) * (1 + sc1) + s1)[:, None]
        q = h @ self.q + self.q_bias
        k = h @ self.k + self.k_bias
        v = h @ self.v + self.v_bias
        logits = (q * self.scale) @ (k.transpose(2, 3) * self.scale)
        prob = torch.softmax(logits + mask[:, None, None, :], dim=-1)
        x = x + g1 * (((prob @ v) @ self.out).sum(1) + self.bias)
        return x + g2 * self.mlp(self.n2(x) * (1 + sc2) + s2)


class Gelu(torch.nn.Module):
    def forward(self, x):
        # Abramowitz & Stegun 7.1.26, because EVEngine has no ONNX Erf.
        v = x * (0.5 ** 0.5)
        t = 1 / (1 + 0.3275911 * v.abs())
        p = ((((1.061405429*t - 1.453152027)*t + 1.421413741)*t
              - 0.284496736)*t + 0.254829592)*t
        return 0.5 * (x + x.abs() * (1 - p * torch.exp(-v*v)))


class Decoder(torch.nn.Module):
    def __init__(self, loaded):
        super().__init__()
        self.model = loaded.model
        self.norm = loaded.norm

    def forward(self, z, u, mask):
        return self.norm.inv(self.model.decode(z, u, mask))


def decoder_assets(a, vae, z):
    loaded = load_decoder(vae)
    model = Decoder(loaded).eval()
    z = z[:8]
    n = (loaded.model.n_head(z).argmax(-1) + 1).clamp(min=3)[:, None]
    pos = torch.arange(128)[None]
    valid = pos < n
    u = pos.float() / (n - 1) * valid
    ref = model(z, u, valid)
    for i, block in enumerate(loaded.model.dec.blocks):
        block.mlp[1] = Gelu()
        loaded.model.dec.blocks[i] = DecoderBlock(block)
    # A finite additive attention mask avoids exporting a Where with -infinity.
    export(a.output, "decoder", model, {"z": z, "u": u, "mask": (~valid).float()*-10000}, ref)
    stats = json.loads((a.source / "data/token_stats_head.json").read_text())
    latent = json.loads((vae / "latent_stats_head.json").read_text())
    np.array(stats["root_mu"] + latent["mu"] + stats["root_sd"] + latent["sd"],
             dtype=np.float32).tofile(a.output / "normalization.bin")


def load_decoder(vae):
    from hairdeck.cards.vae import load_vae
    return load_vae(str(vae), "cpu")


@torch.no_grad()
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--decoder-only", action="store_true")
    a = parser.parse_args()
    sys.path.insert(0, str(a.source.resolve()))
    from hairdeck.ckpt import load
    from hairdeck.models.imgmodel import ImgSetDiT

    a.output.mkdir(parents=True, exist_ok=True)
    vae = a.source / "ckpt/card_vae"
    z = torch.from_numpy(np.load(vae / "latents_test_head.npy")[:90]).float()
    export(a.output, "length", load_decoder(vae).model.n_head, {"x": z})
    decoder_assets(a, vae, z)
    if a.decoder_only:
        return
    model = ImgSetDiT(40, n_ctx=789).eval()
    model.load_state_dict(load(str(a.source / "ckpt/image_model/model.safetensors"))["ema"])
    x = torch.randn(1, 192, 40, generator=torch.Generator().manual_seed(0))
    inputs = {"x": x, "t": torch.ones(1), "ctx": model.null_ctx[None]}
    ref = model(*inputs.values())
    for block in model.blocks:
        block.attn = HeadAttention(block.attn)
        block.xattn = HeadAttention(block.xattn, inputs["ctx"])
        block.mlp[0] = RowLinear(block.mlp[0])
        block.mlp[2] = RowLinear(block.mlp[2])
    export(a.output, "dit", Unconditional(model), {"x": x, "t": inputs["t"]}, ref)


if __name__ == "__main__":
    main()
