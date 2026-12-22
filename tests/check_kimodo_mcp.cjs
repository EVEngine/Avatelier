// Run from the Avatelier root with Node.js. --bridge supplies a local TCP test peer.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const net = require('node:net');
const {spawn} = require('node:child_process');
const readline = require('node:readline');
const {once} = require('node:events');
const exe = path.resolve('build/km-engine/Release/avatelier_kimodo.exe');
const out = fs.mkdtempSync(path.resolve('build/kimodo-mcp-'));
const bridge = process.argv.includes('--bridge');
const name = 'avatelier_kimodo_generate';
const peer = net.createServer(socket => {
  readline.createInterface({input:socket}).on('line', line => {
    const {id,method} = JSON.parse(line);
    if (id === undefined) return;
    const result = method === 'tools/list' ? {tools:[{name:'test_engine'}]} :
      method === 'initialize' ? {protocolVersion:'2025-06-18',capabilities:{tools:{}}} : {engine:true};
    socket.write(JSON.stringify({jsonrpc:'2.0',id,result})+'\n');
  });
});
async function test() {
  const env = {...process.env, AVATELIER_KIMODO_PROFILE:'1'};
  delete env.PYTHONPATH;
  delete env.PYTHONHOME;
  if (bridge) {
    peer.listen(0,'127.0.0.1');
    await once(peer,'listening');
    Object.assign(env,{EVE_MCP_HOST:'127.0.0.1',EVE_MCP_PORT:String(peer.address().port),
      EVE_MCP_KIMODO_BIN:exe,EVE_MCP_KIMODO_MODEL:path.resolve('data/kimodo'),EVE_MCP_KIMODO_OUT:out});
  }
  const p = bridge ? spawn(process.execPath,['third_party/EVEngine/tools/eve-mcp/server.js'],{env}) :
    spawn(exe,['--mcp','--out',out],{env});
  const exit = once(p,'exit');
  p.stderr.on('data',buf=>{if (/error|fail/i.test(buf)) process.stderr.write(buf)});
  const lines = readline.createInterface({input:p.stdout})[Symbol.asyncIterator]();
  const send = (method,params,id) => p.stdin.write(JSON.stringify({jsonrpc:'2.0',method,params,id})+'\n');
  async function rpc(id,method,params={}) {
    send(method,params,id);
    const response = JSON.parse((await lines.next()).value);
    assert.equal(response.jsonrpc,'2.0');
    assert.equal(response.id,id);
    assert(!response.error,JSON.stringify(response.error));
    return response.result;
  }
  try {
    await rpc(0,'initialize',{protocolVersion:'2025-06-18',capabilities:{},clientInfo:{name:'test',version:'1'}});
    send('notifications/initialized',{});
    const tools = (await rpc('list','tools/list')).tools;
    assert(tools.some(t=>t.name===name));
    if(bridge) {
      assert(tools.some(t=>t.name==='test_engine'));
      assert((await rpc('engine','tools/call',{name:'test_engine'})).engine);
    }
    const args = {prompt:'A person walks forward.',frames:30,steps:4,seed:42};
    const call = (id,a)=>rpc(id,'tools/call',{name,arguments:a});
    assert((await call(2,{...args,steps:0})).isError);
    assert((await call(3,{...args,out:'../'})).isError);
    assert.deepEqual(fs.readdirSync(out),[]);
    let first;
    for (const id of [4,5]) {
      const result = await call(id,args);
      assert(!result.isError,JSON.stringify(result));
      const r = result.structuredContent;
      assert.equal(r.sessionReused,id===5);
      assert.equal(r.frames,30);
      assert.match(r.gpu,/R9700/);
      assert.equal(r.projection,'FP16');
      assert(r.residentBytes>0);
      for (const file of [r.csv,r.npz]) assert(file.startsWith(out+path.sep) && fs.statSync(file).size>0);
      assert.equal(fs.readFileSync(r.csv,'utf8').trim().split('\n').length,31);
      if(first) {
        assert.notEqual(first.npz,r.npz);
        assert.deepEqual(fs.readFileSync(first.npz),fs.readFileSync(r.npz));
      }
      first=r;
      console.log(JSON.stringify(r));
    }
    await rpc('ping','ping');
    p.stdin.end();
    assert.equal((await exit)[0],0);
    console.log('PASS',bridge?'bridge':'stdio');
  } finally {
    if(p.exitCode===null) p.kill();
    peer.close();
  }
}
const timer=setTimeout(()=>{console.error('Timeout');process.exit(1)},120000);
test().catch(e=>{console.error(e);process.exitCode=1}).finally(()=>clearTimeout(timer));
