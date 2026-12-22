#pragma once
namespace km { inline constexpr char toolSchema[] = R"json({
        "name":"avatelier_kimodo_generate",
        "description":"Generate 30 fps SOMA motion from text using native EVEngine Vulkan. Returns local NPZ and retargeted CSV paths. The first request loads GPU weights.",
        "outputSchema":{"type":"object","properties":{"csv":{"type":"string"},"npz":{"type":"string"},"frames":{"type":"integer"}},"required":["csv","npz","frames"]},
        "inputSchema":{"type":"object","additionalProperties":false,"required":["prompt"],"properties":{
            "prompt":{"type":"string","minLength":1,"maxLength":8192,"description":"Motion description, preferably in English"},
            "frames":{"type":"integer","minimum":2,"maximum":4948,"default":90},
            "steps":{"type":"integer","minimum":2,"maximum":1000,"default":20},
            "seed":{"type":"integer","minimum":0,"maximum":4294967295,"default":42}
        }}
    })json"; }
