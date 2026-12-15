/* Inserted into an offline copy of the UI by test_ui.py. No serial device. */
(async () => { try {
  const assert=(ok,why)=>{ if (!ok) throw Error(why); };
  const written=[];
  connected=true;
  writer={desiredSize:1,write:data=>written.push(new TextDecoder().decode(data))};
  assert(new TextDecoder().decode(encodeCommand("123456789"))==="!123456789*29B1\n","CRC");
  const decode=masterDecoder();
  const sample=Uint8Array.of(165,90,1,7,10,...Array(14).fill(0),13,213);
  assert(!decode(encodeCommand('Z CONFIRM')),'bridge filters text');
  assert(!decode(sample.slice(0,10)) && decode(sample.slice(10))[4]===10,'split master frame');
  const corrupted=sample.slice(); corrupted[4]++;
  assert(!decode(corrupted),'bad master CRC');
  assert(decode(Uint8Array.of(...sample,...sample)).length===21,'no replay of backlog');
  handleLine('S,M,10000,150,8,00FF,0,2,OK,1,0,00');
  handleLine('Q,0,30,0,-120,0,0,0,0');
  assert(ready() && targets[3]===1.2,'feedback alignment');
  // A large slider drag must produce a bounded sequence, never one large A.
  const slider=els[0].range;
  slider.value='2'; slider.dispatchEvent(new Event('input'));
  assert(manualOutput && targets[0]===2,'slider starts trajectory');
  let clock=manualOutput.at, previousSent=0, delayed=[];
  for(let k=0;k<520 && manualOutput;k++) {
    clock+=20;
    lastS=lastQ=Date.now();
    await pumpManualTarget(clock);
    const packet=written.filter(x=>x.startsWith('!A ')).at(-1);
    const q=Number(packet.slice(1,packet.indexOf('*')).split(' ')[1]);
    assert(Math.abs(q-previousSent)<=0.00411,'slider increment bounded');
    assert(Math.abs(q-actual[0])<=0.0801,'slider waits for feedback');
    previousSent=q;
    delayed.push(q);
    if(delayed.length>5) actual[0]=delayed.shift();
  }
  assert(!manualOutput && previousSent>1.999,'large drag reaches requested target');
  handleLine('Q,0,30,0,-120,0,0,0,0');
  slider.value='2'; slider.dispatchEvent(new Event('input'));
  clock=manualOutput.at;
  for(let k=0;k<60;k++) {lastS=lastQ=Date.now(); await pumpManualTarget(clock+=20);}
  assert(manualOutput.sent[0]<=0.0501,'stalled feedback does not advance reference');
  const beforeStale=written.length;
  lastQ=Date.now()-200;
  await pumpManualTarget(clock+=20);
  assert(written.length===beforeStale,'no trajectory step from old feedback');
  lastS=lastQ=Date.now();
  stopMotion();
  assert(!manualOutput && written.at(-1).startsWith('!S*'),'stop cancels pending destination');
  handleLine('Q,0,30,0,-120,0,0,0,0');
  $('btnManual').click();
  assert(written.filter(c=>c.startsWith('!M*')).length===1,'mode');
  liveCapture=true;
  handleLine('S,O,0,60,8,00FF,0,2,OK,1,0,00');
  handleLine('Q,0,30,0,-125,0,0,0,0');
  assert(liveFrames.length===1 && liveFrames[0][3]===1.25,'teach uses current frame');
  assert($('mode').textContent==='重力补偿','mode label');
  liveCapture=false;
  handleLine('S,M,10000,150,8,00FF,0,2,OK,1,0,00');
  handleLine('Q,0,30,0,-125,0,0,0,0');
  playPath([actual.slice(),actual.slice()],false,20,true);
  assert(playTimer!==null,'playback start');
  $('btnStopPlay').click();
  assert(playTimer===null && written.at(-1).startsWith('!S*'),'stop');
  handleLine('S,M,10000,150,8,00FF,0,3,JUMP,1,0,00');
  assert(!ready() && $('guard').textContent.includes('保护保持'),'hold');
  handleLine('S,M,10000,150,7,00F7,0,4,AXIS,1,0,08');
  assert($('guard').textContent.includes('J4'),'fault bit');
  let lockedAtClose=false, closeCount=0;
  const mockPort = {
    readable: new ReadableStream({start(c) {
      c.enqueue(new TextEncoder().encode('S,M,0,0,0,0000,0,0,OFF,1,0,00\nQ,0,30,0,-125,0,0,0,0\n'));
    }}),
    async close() { lockedAtClose=this.readable.locked; closeCount++; }
  };
  port=mockPort;
  writer={releaseLock(){}};
  keepReading=true;
  armState=0;
  bridge=false;
  readTask=readLoop(mockPort);
  await Promise.resolve();
  await disconnect();
  assert(!lockedAtClose && closeCount===1 && !connected && !readTask,'disconnect releases stream before closing');
  assert(!mockPort.readable.locked,'port available for reconnect');
  document.body.textContent='UI_TEST_PASS';
} catch (e) {
  document.body.textContent='UI_TEST_FAIL '+e.stack;
}})();
