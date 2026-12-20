// lwis io entries capture for /dev/lwis-csi — correct pack(4) layout.
// struct lwis_cmd_pkt: cmd_id(+0,u32) ret(+4,s32) next(+8,ptr)
// struct lwis_cmd_io_entries: header(16) + num_io_entries(+16,u32) + io_entries ptr(+24 after pad? NO: pack4 => ptr at +20!)
// wait — pack(4) alignment: header 16 bytes (4+4+8), then u32 num at +16, ptr aligned to 4 => +20.
// io_entry stride 40: type(+0) union(+4): rw bid(+4) offset(+8,u64) val(+16,u64); mod +mask(+24)

var LWIS_REG_IO = 0x30000;
var writeCount = 0;
var out = [];

function scanIoEntries(pktPtr) {
  try {
    var cmd = pktPtr.readU32();
    if (cmd !== LWIS_REG_IO) return;
    var num = pktPtr.add(16).readU32();
    if (num > 2000) return;
    var arrPtr = pktPtr.add(20).readPointer();
    var lines = [];
    for (var i = 0; i < num; i++) {
      var e = arrPtr.add(i * 40);
      var type = e.readS32();
      var bid = e.add(4).readS32();
      if (bid < 0 || bid > 24) continue;
      var off = e.add(8).readU64();
      var line;
      if (type === 2) { // WRITE
        var val = e.add(16).readU64();
        line = 'W b' + bid + ' ' + off.toString(16) + ' ' + val.toString(16);
      } else if (type === 4) { // MODIFY
        var val2 = e.add(16).readU64();
        var mask = e.add(24).readU64();
        line = 'M b' + bid + ' ' + off.toString(16) + ' ' + val2.toString(16) + '/' + mask.toString(16);
      } else if (type === 8) { // WAIT
        var us = e.add(4).readU64();
        line = 'T ' + us.toString();
      } else if (type === 0) {
        line = 'R b' + bid + ' ' + off.toString(16);
      } else if (type === 3) {
        line = 'WB b' + bid + ' ' + off.toString(16);
      } else {
        line = 't' + type + ' b' + bid + ' ' + off.toString(16);
      }
      lines.push(line);
    }
    if (lines.length) {
      out.push('--- packet (' + lines.length + ')');
      out = out.concat(lines);
    }
  } catch (err) {}
}

var ioctlPtr = Module.getExportByName(null, 'ioctl');
Interceptor.attach(ioctlPtr, {
  onEnter: function(args) {
    var req = args[1].toUInt32();
    // LWIS_CMD_PACKET = _IOWR('L', 100, ...) — type 'L' = 0x4c in bits 8-15
    if (((req >> 8) & 0xff) !== 0x4c) return;
    this.pkt = args[2];
  },
  onLeave: function(ret) {
    if (!this.pkt) return;
    var p = this.pkt;
    // walk the packet chain
    for (var depth = 0; depth < 64 && !p.isNull(); depth++) {
      scanIoEntries(p);
      try { p = p.add(8).readPointer(); } catch (e) { break; }
    }
  }
});

// flush on demand
var flush = function() {
  if (out.length) {
    send({type: 'lwis', lines: out});
    out = [];
  }
};
setInterval(flush, 700);
