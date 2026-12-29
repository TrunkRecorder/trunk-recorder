#include "p25_parser.h"
#include "../formatter.h"

using namespace csv;

P25Parser::P25Parser() {}

void P25Parser::set_metadata_enabled(bool enabled) {
  metadata_enabled = enabled;
}


void P25Parser::load_freq_table(std::string custom_freq_table_file, int sys_num) {

  if (custom_freq_table_file == "") {
    return;
  } else {
    BOOST_LOG_TRIVIAL(info) << "Loading Custom Frequency Table File: " << custom_freq_table_file;
  }

  CSVFormat format;
  format.trim({' ', '\t'});
  CSVReader reader(custom_freq_table_file, format);
  std::vector<std::string> headers = reader.get_col_names();

  if (headers[0] != "TABLEID" || headers[1] != "TYPE" || headers[2] != "BASE" || headers[3] != "SPACING" || headers[4] != "OFFSET" ) {
    BOOST_LOG_TRIVIAL(error) << "Cuustom Frequency Table File Invalid Headers.";
  }

  for (CSVRow &row : reader) { // Input iterator
    unsigned long id = row["TABLEID"].get<unsigned long>() - 1; //CSV Format is One-Based, but the Standard is Zero-Based.
    std::string type = row["TYPE"].get<std::string>();
    unsigned long frequency = row["BASE"].get<double>() * 1000000;
    unsigned long step = row["SPACING"].get<double>() * 1000;

    // Need to remove the "+" sign from positive numbers if it exists.
    std::string offset_string = row["OFFSET"].get<std::string>();
    if(offset_string[0] == '+'){
      offset_string = offset_string.substr(1);
    }

    long offset = std::stol(offset_string) * 1000000;

    Freq_Table temp_table;
    temp_table.id = id;
    temp_table.frequency = frequency;
    temp_table.step = step;
    temp_table.offset = offset;

    if(type == "FDMA"){
      temp_table.phase2_tdma = false;
      temp_table.slots_per_carrier = 1;
      temp_table.bandwidth = 12.5;
    }
    else
    {
      temp_table.phase2_tdma = true;
      temp_table.slots_per_carrier = 2;
      temp_table.bandwidth = 12.5; // 2-slot TDMA is 12.5 kHz (TIA-102.AABC-D Table 2.3.40-1)
    }

    BOOST_LOG_TRIVIAL(info) << "Adding Frequency Table:\t" << id << "\t" << type << "\t" << frequency << "\t" << step << "\t" << offset;
  
    add_freq_table(id, temp_table, sys_num);
  }

  custom_freq_table_loaded = true;

}

void P25Parser::add_freq_table(int freq_table_id, Freq_Table temp_table, int sys_num) {
  /*std::cout << "Add  - Channel id " << std::dec << chan_id << " freq " <<
    temp_table.frequency << " offset " << temp_table.offset << " step " <<
   temp_table.step << " slots/carrier " << temp_table.slots_per_carrier  << std::endl;
*/
  freq_tables[sys_num][freq_table_id] = temp_table;
}

long P25Parser::get_tdma_slot(int chan_id, int sys_num) {
  long channel = chan_id & 0xfff;

  it = freq_tables[sys_num].find((chan_id >> 12) & 0xf);

  if (it != freq_tables[sys_num].end()) {
    Freq_Table temp_table = it->second;

    if (temp_table.phase2_tdma) {
      return channel & 1;
    }
  }

  return -1;
}

double P25Parser::get_bandwidth(int chan_id, int sys_num) {
  it = freq_tables[sys_num].find((chan_id >> 12) & 0xf);

  if (it != freq_tables[sys_num].end()) {
    Freq_Table temp_table = it->second;
    return temp_table.bandwidth;
  }

  return 0;
}

double P25Parser::channel_id_to_frequency(int chan_id, int sys_num) {
  // long id      = (chan_id >> 12) & 0xf;
  long channel = chan_id & 0xfff;

  it = freq_tables[sys_num].find((chan_id >> 12) & 0xf);

  if (it != freq_tables[sys_num].end()) {
    Freq_Table temp_table = it->second;

    if (temp_table.phase2_tdma) {
      return temp_table.frequency + temp_table.step * int(channel / temp_table.slots_per_carrier);
    } else {
      return temp_table.frequency + temp_table.step * channel;
    }
  }
  return 0;
}

std::string P25Parser::channel_id_to_freq_string(int chan_id, int sys_num) {
  double f = channel_id_to_frequency(chan_id, sys_num);

  if (f == 0) {
    return "ID"; // << std::hex << chan_id;
  } else {
    std::ostringstream strs;
    strs << f / 1000000.0;
    return strs.str();
  }
}

std::string P25Parser::channel_to_string(int chan, int sys_num) {

  long bandplan = (chan >> 12) & 0xf;
  long channel = chan & 0xfff;

  std::ostringstream strs;
  strs << std::setfill('0') << std::setw(2) << bandplan << "-" << std::setfill('0') << std::setw(4) << channel;
  return strs.str();
}

unsigned long P25Parser::bitset_shift_mask(boost::dynamic_bitset<> &tsbk, int shift, unsigned long long mask) {
  boost::dynamic_bitset<> bitmask(tsbk.size(), mask);
  unsigned long result = ((tsbk >> shift) & bitmask).to_ulong();

  // std::cout << "    " << std::dec<< shift << " " << tsbk.size() << " [ " <<
  // mask << " ]  = " << result << " - " << ((tsbk >> shift) & bitmask) <<
  // std::endl;
  return result;
}

unsigned long P25Parser::bitset_shift_left_mask(boost::dynamic_bitset<> &tsbk, int shift, unsigned long long mask) {
  boost::dynamic_bitset<> bitmask(tsbk.size(), mask);
  unsigned long result = ((tsbk << shift) & bitmask).to_ulong();

  // std::cout << "    " << std::dec<< shift << " " << tsbk.size() << " [ " <<
  // mask << " ]  = " << result << " - " << ((tsbk >> shift) & bitmask) <<
  // std::endl;
  return result;
}

// MFID $00 marks a standard message, and $01 is reserved for the same purpose. Any other value is a
// manufacturer-specific message, whose opcode has its own meaning and layout.
bool P25Parser::is_standard_mfid(unsigned long mfid) {
  return (mfid == 0x00) || (mfid == 0x01);
}

TrunkMessage P25Parser::new_message(unsigned long opcode, unsigned long nac, int sys_num) {
  TrunkMessage message;

  message.message_type = UNKNOWN;
  message.source = -1;
  message.wacn = 0;
  message.nac = nac;
  message.sys_id = 0;
  message.sys_rfss = 0;
  message.sys_site_id = 0;
  message.sys_num = sys_num;
  message.talkgroup = 0;
  message.emergency = false;
  message.encrypted = false;
  message.duplex = false;
  message.mode = false;
  message.priority = 0;
  message.phase2_tdma = false;
  message.tdma_slot = 0;
  message.freq = 0;
  message.opcode = opcode;
  message.patch_data.sg = 0;
  message.patch_data.ga1 = 0;
  message.patch_data.ga2 = 0;
  message.patch_data.ga3 = 0;
  return message;
}

// Point the message at a channel: its frequency and, on a TDMA identifier, its slot.
void P25Parser::set_channel(TrunkMessage &message, unsigned long ch, int sys_num) {
  long slot = get_tdma_slot(ch, sys_num);

  message.freq = channel_id_to_frequency(ch, sys_num);
  message.phase2_tdma = (slot >= 0);
  message.tdma_slot = (slot >= 0) ? slot : 0;
}

// Service Options octet: emergency, protected, duplex, mode and a 3 bit priority.
void P25Parser::set_service_options(TrunkMessage &message, unsigned long opts) {
  message.emergency = (bool)(opts & 0x80);
  message.encrypted = (bool)(opts & 0x40);
  message.duplex = (bool)(opts & 0x20);
  message.mode = (bool)(opts & 0x10);
  message.priority = opts & 0x07;
}

std::vector<TrunkMessage> P25Parser::decode_mbt_data(unsigned long opcode, boost::dynamic_bitset<> &header, boost::dynamic_bitset<> &mbt_data, unsigned long sa, unsigned long nac, int sys_num) {
  std::vector<TrunkMessage> messages;
  TrunkMessage message = new_message(opcode, nac, sys_num);
  // Alternate MBT header: octet 2 is the MFID, octets 3-5 the source address (sa) and, in the voice
  // channel grants, octet 8 is the Service Options.
  unsigned long mfid = bitset_shift_mask(header, 72, 0xff);
  unsigned long opts = bitset_shift_mask(header, 24, 0xff);

  BOOST_LOG_TRIVIAL(debug) << "decode_mbt_data: $" << opcode;
  if (mfid == 0x90) { // Motorola
    if (opcode == 0x02) { // MOT_GRG_CN_GRANT_EXP, grp regroup voice channel grant
      unsigned long ch1 = bitset_shift_mask(mbt_data, 80, 0xffff);
      unsigned long ch2 = bitset_shift_mask(mbt_data, 64, 0xffff);
      unsigned long sg = bitset_shift_mask(mbt_data, 48, 0xffff);

      message.message_type = GRANT;
      message.talkgroup = sg;
      message.source = sa;
      set_service_options(message, opts);
      set_channel(message, ch1, sys_num);

      if (metadata_enabled) {
        std::ostringstream os;
        os << "mbt02\tmfid90_grg_cn_grant_exp\tChannel 1 ID: " << channel_to_string(ch1, sys_num) << "\tFreq: " << format_freq(message.freq) << "\tChannel 2 ID: " << channel_to_string(ch2, sys_num) << "\tFreq: " << format_freq(channel_id_to_frequency(ch2, sys_num)) << "\tsg " << std::setw(7) << sg << "\tTDMA " << get_tdma_slot(ch1, sys_num) << "\tsa " << sa << "\tEncrypt " << message.encrypted << "\tBandwidth: " << get_bandwidth(ch1, sys_num);
        message.meta = os.str();
        BOOST_LOG_TRIVIAL(debug) << message.meta;
      }
    } else {
      BOOST_LOG_TRIVIAL(debug) << "mbt mfid90 other: " << opcode;
      return messages;
    }
  } else if (!is_standard_mfid(mfid)) {
    BOOST_LOG_TRIVIAL(debug) << "mbt mfid $" << std::hex << mfid << " other: " << opcode;
    return messages;
  } else if (opcode == 0x0) { // grp voice channel grant
    unsigned long ch1 = bitset_shift_mask(mbt_data, 64, 0xffff);
    unsigned long ch2 = bitset_shift_mask(mbt_data, 48, 0xffff);
    unsigned long ga = bitset_shift_mask(mbt_data, 32, 0xffff);

    message.message_type = GRANT;
    message.talkgroup = ga;
    message.source = sa;
    set_service_options(message, opts);
    set_channel(message, ch1, sys_num);

    if (metadata_enabled) {
      std::ostringstream os;
      os << "mbt00\tChan Grant\tChannel 1 ID: " << channel_to_string(ch1, sys_num) << "\tFreq: " << format_freq(message.freq) << "\tChannel 2 ID: " << channel_to_string(ch2, sys_num) << "\tFreq: " << format_freq(channel_id_to_frequency(ch2, sys_num)) << "\tga " << std::setw(7) << ga << "\tTDMA " << get_tdma_slot(ch1, sys_num) << "\tsa " << sa << "\tEncrypt " << message.encrypted << "\tBandwidth: " << get_bandwidth(ch1, sys_num);
      message.meta = os.str();
      BOOST_LOG_TRIVIAL(debug) << message.meta;
    }
  } else if (opcode == 0x028) { // grp_aff_rsp
    unsigned long mfrid = bitset_shift_mask(header, 72, 0xff); // header octet 2
    unsigned long wacn = (bitset_shift_mask(header, 16, 0xffff) << 4) + bitset_shift_mask(mbt_data, 188, 0xf); // header octets 8-9 carry the upper 16 bits
    unsigned long syid = bitset_shift_mask(mbt_data, 176, 0xfff);
    unsigned long gid = bitset_shift_mask(mbt_data, 160, 0xffff);
    unsigned long ada = bitset_shift_mask(mbt_data, 144, 0xffff);
    unsigned long ga = bitset_shift_mask(mbt_data, 128, 0xffff);
    unsigned long lg = bitset_shift_mask(mbt_data, 127, 0x1);
    unsigned long gav = bitset_shift_mask(mbt_data, 120, 0x3);

    if (metadata_enabled) {
      std::ostringstream os;
      os << "mbt28\tmbt(0x28) grp_aff_rsp:\tMFRID: " << mfrid <<  "\tWACN: " <<  wacn << "\tSYID: " << syid << "\tLG: " << lg << "\tGAV: " << gav << "\tADA: " << ada << "\tGA: " << ga << "\tLG: " << lg << "\tGID: " << gid;
      message.meta = os.str();
      BOOST_LOG_TRIVIAL(debug) << message.meta;
    }
  } else if (opcode == 0x3a) { // rfss status
    unsigned long syid = bitset_shift_mask(header, 48, 0xfff);
    unsigned long rfid = bitset_shift_mask(mbt_data, 88, 0xff);
    unsigned long stid = bitset_shift_mask(mbt_data, 80, 0xff);
    unsigned long ch1 = bitset_shift_mask(mbt_data, 64, 0xffff);
    // unsigned long ch2 = bitset_shift_mask(mbt_data, 48, 0xffff);
    // unsigned long f1   = channel_id_to_frequency(ch1, sys_num);
    // unsigned long f2   = channel_id_to_frequency(ch2, sys_num);
    message.message_type = SYSID;
    message.sys_id = syid;
    message.sys_rfss = rfid;
    message.sys_site_id = stid;
    if (metadata_enabled) {
      std::ostringstream os;
      os << "mbt3a rfss status: syid: " << syid << " rfid " << rfid << " stid " << stid << " ch1 " << channel_to_string(ch1, sys_num) << "(" << channel_id_to_freq_string(ch1, sys_num) << ")";
      message.meta = os.str();
      BOOST_LOG_TRIVIAL(debug) << message.meta;
    }
  } else if (opcode == 0x3b) { // network status
    unsigned long wacn = bitset_shift_mask(mbt_data, 76, 0xfffff);
    unsigned long syid = bitset_shift_mask(header, 48, 0xfff);
    unsigned long ch1 = bitset_shift_mask(mbt_data, 56, 0xffff);
    unsigned long ch2 = bitset_shift_mask(mbt_data, 40, 0xffff);
    unsigned long f1 = channel_id_to_frequency(ch1, sys_num);
    unsigned long f2 = channel_id_to_frequency(ch2, sys_num);

    if (f1 && f2) {
      message.message_type = STATUS;
      message.wacn = wacn;
      message.sys_id = syid;
      message.freq = f1;
    }
    BOOST_LOG_TRIVIAL(debug) << "mbt3b net stat: wacn " << std::dec << wacn << " syid " << syid << " ch1 " << channel_to_string(ch1, sys_num) << "(" << channel_id_to_freq_string(ch1, sys_num) << ") ";
  } else if (opcode == 0x3c) { // adjacent status
    unsigned long syid = bitset_shift_mask(header, 48, 0xfff);
    unsigned long rfid = bitset_shift_mask(header, 24, 0xff);
    unsigned long stid = bitset_shift_mask(header, 16, 0xff);
    unsigned long ch1 = bitset_shift_mask(mbt_data, 80, 0xffff);
    unsigned long ch2 = bitset_shift_mask(mbt_data, 64, 0xffff);
    BOOST_LOG_TRIVIAL(debug) << "mbt3c adjacent status "
                             << "syid " << syid << " rfid " << rfid << " stid " << stid << " ch1 " << ch1 << " ch2 " << ch2;
  } else if ((opcode == 0x04) || (opcode == 0x06)) {
    // Unit to Unit Voice Service Channel Grant - Extended (UU_V_CH_GRANT, TIA-102.AABC-D 4.2.5.2) and its
    // Grant Update (UU_V_CH_GRANT_UPDT, 4.2.8.2) share one layout.
    bool is_grant = (opcode == 0x04);
    unsigned long ta = bitset_shift_mask(mbt_data, 112, 0xffffff); // first data block octets 7-9, Target Address
    unsigned long ch = bitset_shift_mask(mbt_data, 96, 0xffff);    // first data block octets 10-11, Channel (T)

    message.message_type = is_grant ? UU_V_GRANT : UU_V_UPDATE;
    message.talkgroup = ta;
    message.source = sa;
    set_service_options(message, opts);
    set_channel(message, ch, sys_num);

    BOOST_LOG_TRIVIAL(debug) << (is_grant ? "mbt04\tUnit to Unit Chan Grant" : "mbt06\tUnit to Unit Chan Update") << "\tChannel ID: " << channel_to_string(ch, sys_num) << "\tFreq: " << format_freq(message.freq) << "\tTarget ID: " << std::setw(7) << ta << "\tTDMA " << get_tdma_slot(ch, sys_num) << "\tSource ID: " << sa;
  } else {
    BOOST_LOG_TRIVIAL(debug) << "mbt other: " << opcode;
    return messages;
  }
  messages.push_back(message);
  return messages;
}

// Two independent channel/group pairs: octets 2-3 with 4-5, and 6-7 with 8-9. This is the layout of
// GRP_V_CH_GRANT_UPDT (TIA-102.AABC-D 4.2.2) and of Motorola's MOT_GRG_CN_GRANT_UPDT. The first pair is left
// in message for the caller to push; when the second pair is a different assignment, the first is pushed here
// and the second takes its place.
void P25Parser::decode_grant_update_pairs(boost::dynamic_bitset<> &tsbk, const std::string &label, TrunkMessage &message, std::vector<TrunkMessage> &messages, int sys_num) {
  unsigned long ch1 = bitset_shift_mask(tsbk, 64, 0xffff);
  unsigned long ga1 = bitset_shift_mask(tsbk, 48, 0xffff);
  unsigned long ch2 = bitset_shift_mask(tsbk, 32, 0xffff);
  unsigned long ga2 = bitset_shift_mask(tsbk, 16, 0xffff);

  auto set_pair = [&](unsigned long ch, unsigned long ga) {
    message.message_type = UPDATE;
    message.talkgroup = ga;
    set_channel(message, ch, sys_num);
    if (metadata_enabled) {
      std::ostringstream os;
      os << label << "\tChannel ID: " << channel_to_string(ch, sys_num) << "\tFreq: " << format_freq(message.freq) << "\tga " << std::setw(7) << ga << "\tTDMA " << get_tdma_slot(ch, sys_num);
      message.meta = os.str();
      BOOST_LOG_TRIVIAL(debug) << message.meta;
    }
  };

  set_pair(ch1, ga1);

  // Second pair: skip an exact repeat of the first, the null group and an unused channel. Both pairs can be
  // on one TDMA carrier, so don't compare frequencies.
  if (((ch2 != ch1) || (ga2 != ga1)) && (ga2 != 0) && (ch2 != 0xffff)) {
    messages.push_back(message);
    set_pair(ch2, ga2);
  }
}

// Motorola (MFID $90) messages. Returns false for an opcode that isn't decoded.
bool P25Parser::decode_tsbk_motorola(boost::dynamic_bitset<> &tsbk, unsigned long opcode, TrunkMessage &message, std::vector<TrunkMessage> &messages, int sys_num) {
  if ((opcode == 0x00) || (opcode == 0x01)) { // MOT_GRG_ADD_CMD and MOT_GRG_DEL_CMD: a supergroup and up to three of its talkgroups
    bool is_add = (opcode == 0x00);
    unsigned long sg = bitset_shift_mask(tsbk, 64, 0xffff);
    unsigned long ga1 = bitset_shift_mask(tsbk, 48, 0xffff);
    unsigned long ga2 = bitset_shift_mask(tsbk, 32, 0xffff);
    unsigned long ga3 = bitset_shift_mask(tsbk, 16, 0xffff);
    BOOST_LOG_TRIVIAL(debug) << (is_add ? "tsbk00\tMoto Patch Add \tsg: " : "tsbk01\tMoto Patch Delete \tsg: ") << sg << "\tga1: " << ga1 << "\tga2: " << ga2 << "\tga3: " << ga3;
    message.message_type = is_add ? PATCH_ADD : PATCH_DELETE;
    message.patch_data.sg = sg;
    message.patch_data.ga1 = ga1;
    message.patch_data.ga2 = ga2;
    message.patch_data.ga3 = ga3;
  } else if (opcode == 0x02) { // MOT_GRG_CN_GRANT, MOTOROLA_OSP_PATCH_GROUP_CHANNEL_GRANT
    unsigned long opts = bitset_shift_mask(tsbk, 72, 0xff);
    unsigned long ch = bitset_shift_mask(tsbk, 56, 0xffff);
    unsigned long sg = bitset_shift_mask(tsbk, 40, 0xffff);
    unsigned long sa = bitset_shift_mask(tsbk, 16, 0xffffff);

    message.message_type = GRANT;
    message.talkgroup = sg;
    message.source = sa;
    set_service_options(message, opts);
    set_channel(message, ch, sys_num);

    if (metadata_enabled) {
      std::ostringstream os;
      os << "tsbk02\tMOTOROLA_OSP_PATCH_GROUP_CHANNEL_GRANT\tChannel ID: " << channel_to_string(ch, sys_num) << "\tFreq: " << format_freq(message.freq) << "\tsg " << std::setw(7) << sg << "\tTDMA " << get_tdma_slot(ch, sys_num) << "\tsa " << sa;
      message.meta = os.str();
      BOOST_LOG_TRIVIAL(debug) << message.meta;
    }
  } else if (opcode == 0x03) { // MOT_GRG_CN_GRANT_UPDT, MOTOROLA_OSP_PATCH_GROUP_CHANNEL_GRANT_UPDATE. No Service Options.
    decode_grant_update_pairs(tsbk, "MOTOROLA_OSP_PATCH_GROUP_CHANNEL_GRANT_UPDATE(0x03): ", message, messages, sys_num);
  } else if (opcode == 0x05) { // MOTOROLA_OSP_TRAFFIC_CHANNEL_ID
    if (metadata_enabled) {
      std::ostringstream os;
      os << "MOTOROLA_OSP_TRAFFIC_CHANNEL_ID(0x05):";
      message.meta = os.str();
      BOOST_LOG_TRIVIAL(debug) << message.meta;
    }
  } else if (opcode == 0x09) { // MOTOROLA_OSP_SYSTEM_LOADING
    unsigned long mk = bitset_shift_mask(tsbk, 76, 0xf);
    unsigned long ms = bitset_shift_mask(tsbk, 70, 0xff);
    unsigned long value = bitset_shift_mask(tsbk, 64, 0xffff);

    if (metadata_enabled) {
      std::ostringstream os;
      os << "MOTOROLA_OSP_SYSTEM_LOADING(0x09): \tScan Marker: " << std::dec << mk << std::setw(4) << ms << " microslots (" << std::hex << std::setfill('0') << std::setw(4) << value << ")";
      message.meta = os.str();
      BOOST_LOG_TRIVIAL(debug) << message.meta;
    }
  } else {
    BOOST_LOG_TRIVIAL(debug) << "tsbk mfid90 other " << std::hex << opcode;
    return false;
  }
  return true;
}

// L3Harris (MFID $A4) messages. Returns false for an opcode that isn't decoded.
bool P25Parser::decode_tsbk_harris(boost::dynamic_bitset<> &tsbk, unsigned long opcode, TrunkMessage &message, int sys_num) {
  if (opcode == 0x30) { // GRG_EXENC_CMD (M/A-COM patch)
    // unsigned long grg_t = bitset_shift_mask(tsbk, 79, 0x1);
    unsigned long grg_g = bitset_shift_mask(tsbk, 78, 0x1);
    unsigned long grg_a = bitset_shift_mask(tsbk, 77, 0x01);
    // unsigned long grg_ssn = bitset_shift_mask(tsbk, 72, 0x1f);  //TODO: SSN should be stored and checked
    unsigned long sg = bitset_shift_mask(tsbk, 56, 0xffff);
    // unsigned long keyid = bitset_shift_mask(tsbk, 40, 0xffff);
    unsigned long rta = bitset_shift_mask(tsbk, 16, 0xffffff);
    // unsigned long algid = (rta >> 16) & 0xff;
    unsigned long ga = rta & 0xffff;
    bool activate = (grg_a == 1);

    if (grg_g == 1) { // Group request
      message.message_type = activate ? PATCH_ADD : PATCH_DELETE;
      message.patch_data.sg = sg;
      message.patch_data.ga1 = ga;
      message.patch_data.ga2 = ga;
      message.patch_data.ga3 = ga;
      BOOST_LOG_TRIVIAL(debug) << "tsbk30 M/A-COM GROUP REQUEST PATCH" << (activate ? "" : " DELETE") << " sg TGID is " << sg << " with TGID " << ga;
    } else { // Unit request: the target is a radio, not a talkgroup, so there is nothing to patch
      BOOST_LOG_TRIVIAL(debug) << "tsbk30 M/A-COM UNIT REQUEST REGROUP" << (activate ? "" : " DELETE") << " sg TGID is " << sg << " with unit " << rta;
    }
  } else {
    BOOST_LOG_TRIVIAL(debug) << "tsbk mfida4 other " << std::hex << opcode;
    return false;
  }
  return true;
}

std::vector<TrunkMessage> P25Parser::decode_tsbk(boost::dynamic_bitset<> &tsbk, unsigned long nac, int sys_num) {
  // self.stats['tsbks'] += 1
  std::vector<TrunkMessage> messages;
  // TSBK is shifted 16 prior for the missing CRC prior to this function
  unsigned long opcode = bitset_shift_mask(tsbk, 88, 0x3f); // x3f
  unsigned long mfid = bitset_shift_mask(tsbk, 80, 0xff);
  TrunkMessage message = new_message(opcode, nac, sys_num);

  BOOST_LOG_TRIVIAL(trace) << "TSBK: opcode: $" << std::hex << opcode << " mfid: $" << mfid;

  // A manufacturer's opcodes have their own meanings, so they are never decoded as the standard message
  // with the same number.
  if (!is_standard_mfid(mfid)) {
    bool decoded = false;

    if (mfid == 0x90) {
      decoded = decode_tsbk_motorola(tsbk, opcode, message, messages, sys_num);
    } else if (mfid == 0xA4) {
      decoded = decode_tsbk_harris(tsbk, opcode, message, sys_num);
    } else {
      BOOST_LOG_TRIVIAL(debug) << "tsbk mfid $" << std::hex << mfid << " other " << opcode;
    }
    if (decoded) {
      messages.push_back(message);
    }
    return messages;
  }

  if (opcode == 0x00) { // Group Voice Channel Grant (GRP_V_CH_GRANT)
    unsigned long opts = bitset_shift_mask(tsbk, 72, 0xff);
    unsigned long ch = bitset_shift_mask(tsbk, 56, 0xffff);
    unsigned long ga = bitset_shift_mask(tsbk, 40, 0xffff);
    unsigned long sa = bitset_shift_mask(tsbk, 16, 0xffffff);

    message.message_type = GRANT;
    message.talkgroup = ga;
    message.source = sa;
    set_service_options(message, opts);
    set_channel(message, ch, sys_num);

    if (metadata_enabled) {
      std::ostringstream os;
      os << "tsbk00\tChan Grant\tChannel ID: " << channel_to_string(ch, sys_num) << "\tFreq: " << format_freq(message.freq) << "\tga " << std::setw(7) << ga << "\tTDMA " << get_tdma_slot(ch, sys_num) << "\tsa " << sa << "\tEncrypt " << message.encrypted << "\tBandwidth: " << get_bandwidth(ch, sys_num);
      message.meta = os.str();
      BOOST_LOG_TRIVIAL(debug) << message.meta;
    }
  } else if (opcode == 0x02) { // Group Voice Channel Grant Update (GRP_V_CH_GRANT_UPDT) : TIA.102-AABC-B-2005 page 34
    // Options are not present in an UPDATE
    decode_grant_update_pairs(tsbk, "tsbk02\tGrant Update", message, messages, sys_num);
  } else if (opcode == 0x03) { //  Group Voice Channel Update-Explicit (GRP_V_CH_GRANT_UPDT_EXP)
    // group voice chan grant update exp : TIA.102-AABC-B-2005 page 56
    bool emergency = (bool)bitset_shift_mask(tsbk, 72, 0x80);
    bool encrypted = (bool)bitset_shift_mask(tsbk, 72, 0x40);
    unsigned long ch1 = bitset_shift_mask(tsbk, 48, 0xffff);
    // unsigned long ch2 = bitset_shift_mask(tsbk, 32, 0xffff);
    unsigned long ga1 = bitset_shift_mask(tsbk, 16, 0xffff);

    message.message_type = UPDATE;
    message.talkgroup = ga1;
    message.emergency = emergency;
    message.encrypted = encrypted;
    set_channel(message, ch1, sys_num);

    if (metadata_enabled) {
      std::ostringstream os;
      os << "tsbk03\tExplicit Grant Update\tTX Channel ID: " << channel_to_string(ch1, sys_num) << "\tFreq: " << format_freq(message.freq) << "\tga " << std::setw(7) << ga1 << "\tTDMA " << get_tdma_slot(ch1, sys_num);
      message.meta = os.str();
      BOOST_LOG_TRIVIAL(debug) << message.meta;
    }
  } else if ((opcode == 0x04) || (opcode == 0x06)) {
    // Unit to Unit Voice Service Channel Grant (UU_V_CH_GRANT, TIA-102.AABC-D 4.2.5.1) and its Grant Update
    // (UU_V_CH_GRANT_UPDT) share one layout. The abbreviated format has no Service Options; octets 2-3 are the Channel.
    bool is_grant = (opcode == 0x04);
    unsigned long ch = bitset_shift_mask(tsbk, 64, 0xffff);
    unsigned long ta = bitset_shift_mask(tsbk, 40, 0xffffff);
    unsigned long sa = bitset_shift_mask(tsbk, 16, 0xffffff);

    message.message_type = is_grant ? UU_V_GRANT : UU_V_UPDATE;
    message.talkgroup = ta;
    message.source = sa;
    set_channel(message, ch, sys_num);

    BOOST_LOG_TRIVIAL(debug) << (is_grant ? "tsbk04\tUnit to Unit Chan Grant" : "tsbk06\tUnit to Unit Chan Update") << "\tChannel ID: " << channel_to_string(ch, sys_num) << "\tFreq: " << format_freq(message.freq) << "\tTarget ID: " << std::setw(7) << ta << "\tTDMA " << get_tdma_slot(ch, sys_num) << "\tSource ID: " << sa;
  } else if (opcode == 0x05) { // Unit To Unit Answer Request
    unsigned long opts = bitset_shift_mask(tsbk, 72, 0xff);
    unsigned long sa = bitset_shift_mask(tsbk, 16, 0xffffff);
    unsigned long si = bitset_shift_mask(tsbk, 40, 0xffffff);

    message.message_type = UU_ANS_REQ;
    message.source = sa;
    message.talkgroup = si;
    set_service_options(message, opts);

    BOOST_LOG_TRIVIAL(debug) << "tsbk05\tUnit To Unit Answer Request\tsa " << sa << "\tSource ID: " << si;
  } else if (opcode == 0x08) {
    BOOST_LOG_TRIVIAL(debug) << "tsbk08: Telephone Interconnect Voice Channel Grant";
  } else if (opcode == 0x09) {
    BOOST_LOG_TRIVIAL(debug) << "tsbk09: Telephone Interconnect Voice Channel Grant Update";
  } else if (opcode == 0x0a) {
    BOOST_LOG_TRIVIAL(debug) << "tsbk0a: Telephone Interconnect Answer Request";
  } else if (opcode == 0x14) {
    bool emergency = (bool)bitset_shift_mask(tsbk, 72, 0x80);
    bool encrypted = (bool)bitset_shift_mask(tsbk, 72, 0x40);
    bool duplex = (bool)bitset_shift_mask(tsbk, 72, 0x20);
    bool mode = (bool)bitset_shift_mask(tsbk, 72, 0x10);
    unsigned long nsapi = bitset_shift_mask(tsbk, 72, 0xf);
    unsigned long chT = bitset_shift_mask(tsbk, 56, 0xffff);
    unsigned long chR = bitset_shift_mask(tsbk, 40, 0xffff);
    unsigned long sa = bitset_shift_mask(tsbk, 16, 0xffffff);
    unsigned long fT = channel_id_to_frequency(chT, sys_num);
    unsigned long fR = channel_id_to_frequency(chR, sys_num);

    message.message_type = DATA_GRANT;
    message.emergency = emergency;
    message.encrypted = encrypted;
    message.duplex = duplex;
    message.mode = mode;
    message.source = sa;
    message.freq = fT;

    BOOST_LOG_TRIVIAL(debug) << "tsbk14\tSNDCP Data Channel Grant\tsa " << sa << "\tChannels: " << chT << "/" << chR << " Freqs: " << format_freq(fT) << "/" << format_freq(fR) << " NSAPI: " << nsapi;
  } else if (opcode == 0x15) {
    BOOST_LOG_TRIVIAL(debug) << "tsbk15: SNDCP Data Page Request";
  } else if (opcode == 0x16) {
    BOOST_LOG_TRIVIAL(debug) << "tsbk16: SNDCP Data Channel Announcement -Explicit";
  } else if (opcode == 0x18) {
    BOOST_LOG_TRIVIAL(debug) << "tsbk18: Status Update";
  } else if (opcode == 0x1a) {
    BOOST_LOG_TRIVIAL(debug) << "tsbk1a: Status Query";
  } else if (opcode == 0x1c) {
    BOOST_LOG_TRIVIAL(debug) << "tsbk1c: Messag Update";
  } else if (opcode == 0x1d) {
    BOOST_LOG_TRIVIAL(debug) << "tsbk1d: Radio Unit Monitor Command";
  } else if (opcode == 0x1f) { // Call Alert
    unsigned long src = bitset_shift_mask(tsbk, 16, 0xffffff);
    unsigned long dst = bitset_shift_mask(tsbk, 40, 0xffffff);

    message.message_type = CALL_ALERT;
    message.source = src;
    message.talkgroup = dst;

    BOOST_LOG_TRIVIAL(info) << "tsbk1f\tCall Alert\tSource Unit: " << std::dec << src << "\tTarget Unit: " << dst;
  } else if (opcode == 0x20) { // Acknowledge response
    // unsigned long mfrid  = bitset_shift_mask(tsbk,80,0xff);
    unsigned long ga = bitset_shift_mask(tsbk, 40, 0xffff);
    unsigned long op = bitset_shift_mask(tsbk, 48, 0xff);
    unsigned long sa = bitset_shift_mask(tsbk, 16, 0xffffff);

    message.message_type = ACKNOWLEDGE;
    message.talkgroup = ga;
    message.source = sa;

    BOOST_LOG_TRIVIAL(debug) << "tsbk20\tAcknowledge Response\tga " << std::dec << ga << "\tsa " << sa << "\tReserved: " << op;
  } else if (opcode == 0x21) {
    BOOST_LOG_TRIVIAL(debug) << "tsbk21: Extended Function Command";
  } else if (opcode == 0x24) {
    BOOST_LOG_TRIVIAL(debug) << "tsbk24: Extended Function Command";
  } else if (opcode == 0x27) {
    BOOST_LOG_TRIVIAL(debug) << "tsbk27: Deny Response";
  } else if (opcode == 0x28) { // Unit Group Affiliation Response
    // unsigned long mfrid  = bitset_shift_mask(tsbk,80,0xff);
    // unsigned long opts  = bitset_shift_mask(tsbk,72,0xff);
    unsigned long ta = bitset_shift_mask(tsbk, 16, 0xffffff);
    unsigned long ga = bitset_shift_mask(tsbk, 40, 0xffff);
    unsigned long aga = bitset_shift_mask(tsbk, 56, 0xffff);
    unsigned long gav = bitset_shift_mask(tsbk, 72, 0x03); // Group Affiliation Value: 0 accept, 1 fail, 2 deny, 3 refused

    if (gav == 0) { // only an accepted affiliation is an affiliation
      message.message_type = AFFILIATION;
      message.source = ta;
      message.talkgroup = ga;
    }

    BOOST_LOG_TRIVIAL(debug) << "tsbk28\tUnit Group Affiliation\tSource ID: " << std::setw(7) << ta << "\tGroup Address: " << std::dec << ga << "\tAnouncement Goup: " << aga << "\tValue: " << gav;
  } else if (opcode == 0x29) { // Secondary Control Channel Broadcast - Explicit
    unsigned long rfid = bitset_shift_mask(tsbk, 72, 0xff);
    unsigned long stid = bitset_shift_mask(tsbk, 64, 0xff);
    // TIA-102.AABC-D 6.2.28: one secondary control channel per packet. Octets 4-5 are Channel (T);
    // octets 7-8 are its Channel (R), the FNE receive (SU transmit) side, not a second control channel.
    unsigned long ch1 = bitset_shift_mask(tsbk, 48, 0xffff);
    unsigned long ch2 = bitset_shift_mask(tsbk, 24, 0xffff);
    unsigned long f1 = channel_id_to_frequency(ch1, sys_num);

    if (f1) {
      message.message_type = CONTROL_CHANNEL;
      message.freq = f1;
      message.talkgroup = 0;
      message.phase2_tdma = false;
      message.tdma_slot = 0;
    }
    if (metadata_enabled) {
      std::ostringstream os;
      os << "tsbk29 secondary cc: rfid " << std::dec << rfid << " stid " << stid << " ch T " << channel_to_string(ch1, sys_num) << "(" << channel_id_to_freq_string(ch1, sys_num) << ") ch R " << channel_to_string(ch2, sys_num) << "(" << channel_id_to_freq_string(ch2, sys_num) << ") ";
      message.meta = os.str();
      BOOST_LOG_TRIVIAL(debug) << message.meta;
    }

  } else if (opcode == 0x2a) { // Group Affiliation Query
    BOOST_LOG_TRIVIAL(debug) << "tsbk2a Group Affiliation Query";
  } else if (opcode == 0x2b) { // Location Registration Response
    // unsigned long mfrid  = bitset_shift_mask(tsbk,80,0xff);
    unsigned long ga = bitset_shift_mask(tsbk, 56, 0xffff);
    unsigned long rv = bitset_shift_mask(tsbk, 72, 0x03);
    unsigned long sa = bitset_shift_mask(tsbk, 16, 0xffffff);

    if (rv == 0) { // Registration Value: 0 accept, 1 fail, 2 deny, 3 refused
      message.message_type = LOCATION;
      message.talkgroup = ga;
      message.source = sa;
    }

    BOOST_LOG_TRIVIAL(debug) << "tsbk2b\tLocation Registration Response\tga " << std::dec << ga << "\tsa " << sa << "\tValue: " << rv;
  } else if (opcode == 0x2c) { // Unit Registration Response
    // unsigned long mfrid  = bitset_shift_mask(tsbk,80,0xff);
    // unsigned long opts  = bitset_shift_mask(tsbk,72,0xff);
    unsigned long sa = bitset_shift_mask(tsbk, 16, 0xffffff);
    unsigned long si = bitset_shift_mask(tsbk, 40, 0xffffff);
    unsigned long rv = bitset_shift_mask(tsbk, 76, 0x03); // Registration Value: 0 accept, 1 fail, 2 deny, 3 refused

    if (rv == 0) {
      // Source Address is the working unit ID the unit will use in grants on this system;
      // Source ID is its home unit ID. They only differ for a roaming unit.
      message.message_type = REGISTRATION;
      message.source = sa;
    }

    BOOST_LOG_TRIVIAL(debug) << "tsbk2c\tUnit Registration Response\tsa " << std::setw(7) << sa << " Source ID: " << si << "\tValue: " << rv;
  } else if (opcode == 0x2d) { //
    BOOST_LOG_TRIVIAL(debug) << "tsbk2d AUTHENTICATION COMMAND";
  } else if (opcode == 0x2e) { //
    BOOST_LOG_TRIVIAL(debug) << "tsbk2e DE-REGISTRATION ACKNOWLEDGE";
  } else if (opcode == 0x2f) { // Unit DeRegistration Ack
    // unsigned long mfrid  = bitset_shift_mask(tsbk,80,0xff);
    // unsigned long opts  = bitset_shift_mask(tsbk,72,0xff);
    unsigned long si = bitset_shift_mask(tsbk, 16, 0xffffff);

    message.message_type = DEREGISTRATION;
    message.source = si;

    BOOST_LOG_TRIVIAL(debug) << "tsbk2f\tUnit Deregistration ACK\tSource ID: " << std::setw(7) << si;
  } else if (opcode == 0x30) {
    BOOST_LOG_TRIVIAL(debug) << "tsbk30 TDMA SYNCHRONIZATION BROADCAST";
  } else if (opcode == 0x31) { //
    BOOST_LOG_TRIVIAL(debug) << "tsbk31 AUTHENTICATION DEMAND";
  } else if (opcode == 0x32) { //
    BOOST_LOG_TRIVIAL(debug) << "tsbk32 AUTHENTICATION RESPONSE";
  } else if (opcode == 0x33) { // iden_up_tdma
    unsigned long iden = bitset_shift_mask(tsbk, 76, 0xf);
    unsigned long channel_type = bitset_shift_mask(tsbk, 72, 0xf);
    unsigned long toff0 = bitset_shift_mask(tsbk, 58, 0x3fff);
    unsigned long spac = bitset_shift_mask(tsbk, 48, 0x3ff);
    unsigned long toff_sign = (toff0 >> 13) & 1;
    long toff = toff0 & 0x1fff;

    if (toff_sign == 0) {
      toff = 0 - toff;
    }
    unsigned long f1 = bitset_shift_mask(tsbk, 16, 0xffffffff);
    // Channel Type, TIA-102.AABC-D Table 2.3.40-1; %0110-%1111 are reserved
    int slots_per_carrier[] = {1, 1, 1, 2, 4, 2};
    double bandwidth[] = {12.5, 12.5, 6.25, 12.5, 25, 12.5};
    if (channel_type > 5) {
      BOOST_LOG_TRIVIAL(debug) << "tsbk33 iden up tdma id " << std::dec << iden << " reserved channel type " << channel_type << ", ignored";
    } else {
      bool chan_tdma;
      if (slots_per_carrier[channel_type] > 1) {
        chan_tdma = true;
      } else {
        chan_tdma = false;
      }
      Freq_Table temp_table = {
          iden,              // id;
          toff * spac * 125, // offset;
          spac * 125,        // step;
          f1 * 5,            // frequency;
          chan_tdma,
          slots_per_carrier[channel_type], // tdma;
          bandwidth[channel_type]};
      add_freq_table(iden, temp_table, sys_num);
      BOOST_LOG_TRIVIAL(debug) << "tsbk33 iden up tdma id " << std::dec << iden << " f " << temp_table.frequency << " offset " << temp_table.offset << " spacing " << temp_table.step << " slots/carrier " << temp_table.slots_per_carrier << " bandwidth " << temp_table.bandwidth;
    }
  } else if (opcode == 0x34) { // iden_up vhf uhf
    unsigned long iden = bitset_shift_mask(tsbk, 76, 0xf);
    unsigned long bwvu = bitset_shift_mask(tsbk, 72, 0xf);
    unsigned long toff0 = bitset_shift_mask(tsbk, 58, 0x3fff);
    unsigned long spac = bitset_shift_mask(tsbk, 48, 0x3ff);
    unsigned long freq = bitset_shift_mask(tsbk, 16, 0xffffffff);
    unsigned long toff_sign = (toff0 >> 13) & 1;
    double bandwidth = 0;

    if (bwvu == 4) {
      bandwidth = 6.25;
    } else if (bwvu == 5) {
      bandwidth = 12.5;
    }
    long toff = toff0 & 0x1fff;

    if (toff_sign == 0) {
      toff = 0 - toff;
    }
    std::string txt[] = {"mob Tx-", "mob Tx+"};
    Freq_Table temp_table = {
        iden,              // id;
        toff * spac * 125, // offset;
        spac * 125,        // step;
        freq * 5,          // frequency;
        false,             // tdma;
        0,                 // slots
        bandwidth};
    add_freq_table(iden, temp_table, sys_num);

    BOOST_LOG_TRIVIAL(debug) << "tsbk34 iden vhf/uhf id " << std::dec << iden << " toff " << toff * spac * 0.125 * 1e-3 << " spac " << spac * 0.125 << " freq " << freq * 0.000005 << " [ " << txt[toff_sign] << "]";
  } else if (opcode == 0x35) { // Time and Date Announcement
    BOOST_LOG_TRIVIAL(debug) << "tsbk35 Time and Date Announcement";
  } else if (opcode == 0x36) { //
    BOOST_LOG_TRIVIAL(debug) << "tsbk36 ROAMING ADDRESS COMMAND";
  } else if (opcode == 0x37) { //
    BOOST_LOG_TRIVIAL(debug) << "tsbk37 ROAMING ADDRESS UPDATE";
  } else if (opcode == 0x38) { //
    BOOST_LOG_TRIVIAL(debug) << "tsbk38 SYSTEM SERVICE BROADCAST";
  } else if (opcode == 0x39) { // secondary cc
    unsigned long rfid = bitset_shift_mask(tsbk, 72, 0xff);
    unsigned long stid = bitset_shift_mask(tsbk, 64, 0xff);
    unsigned long ch1 = bitset_shift_mask(tsbk, 48, 0xffff);
    unsigned long ch2 = bitset_shift_mask(tsbk, 24, 0xffff);
    unsigned long f1 = channel_id_to_frequency(ch1, sys_num);
    unsigned long f2 = channel_id_to_frequency(ch2, sys_num);

    if (f1 && f2) {
      message.message_type = CONTROL_CHANNEL;
      message.freq = f1;
      message.talkgroup = 0;
      message.phase2_tdma = false;
      message.tdma_slot = 0;
      messages.push_back(message);
      message.freq = f2;

      // message.sys_id = syid;
    }
    if (metadata_enabled) {
      std::ostringstream os;
      os << "tsbk39 secondary cc: rfid " << std::dec << rfid << " stid " << stid << " ch1 " << channel_to_string(ch1, sys_num) << "(" << channel_id_to_freq_string(ch1, sys_num) << ") ch2 " << channel_to_string(ch2, sys_num) << "(" << channel_id_to_freq_string(ch2, sys_num) << ") ";
      message.meta = os.str();
      BOOST_LOG_TRIVIAL(debug) << message.meta;
    }
  } else if (opcode == 0x3a) { // rfss status
    unsigned long syid = bitset_shift_mask(tsbk, 56, 0xfff);
    unsigned long rfid = bitset_shift_mask(tsbk, 48, 0xff);
    unsigned long stid = bitset_shift_mask(tsbk, 40, 0xff);
    unsigned long chan = bitset_shift_mask(tsbk, 24, 0xffff);
    message.message_type = SYSID;
    message.sys_id = syid;
    message.sys_rfss = rfid;
    message.sys_site_id = stid;
    if (metadata_enabled) {
      std::ostringstream os;
      os << "tsbk3a rfss status: syid: " << syid << " rfid " << rfid << " stid " << stid << " ch1 " << channel_to_string(chan, sys_num) << "(" << channel_id_to_freq_string(chan, sys_num) << ")";
      message.meta = os.str();
      BOOST_LOG_TRIVIAL(debug) << message.meta;
    }
  } else if (opcode == 0x3b) { // network status
    unsigned long wacn = bitset_shift_mask(tsbk, 52, 0xfffff);
    unsigned long syid = bitset_shift_mask(tsbk, 40, 0xfff);
    unsigned long ch1 = bitset_shift_mask(tsbk, 24, 0xffff);
    unsigned long f1 = channel_id_to_frequency(ch1, sys_num);

    if (f1) {
      message.message_type = STATUS;
      message.wacn = wacn;
      message.sys_id = syid;
      message.freq = f1;
    }
    BOOST_LOG_TRIVIAL(debug) << "tsbk3b net stat: wacn " << std::dec << wacn << " syid " << syid << " ch1 " << channel_to_string(ch1, sys_num) << "(" << channel_id_to_freq_string(ch1, sys_num) << ") ";
  } else if (opcode == 0x3c) { // adjacent status
    unsigned long rfid = bitset_shift_mask(tsbk, 48, 0xff);
    unsigned long stid = bitset_shift_mask(tsbk, 40, 0xff);
    unsigned long ch1 = bitset_shift_mask(tsbk, 24, 0xffff);
    unsigned long f1 = channel_id_to_frequency(ch1, sys_num);
    BOOST_LOG_TRIVIAL(debug) << "tsbk3c\tAdjacent Status\t rfid " << std::dec << rfid << " stid " << stid << " ch1 " << channel_to_string(ch1, sys_num) << "(" << channel_id_to_freq_string(ch1, sys_num) << ") ";

    if (f1) {
      it = freq_tables[sys_num].find((ch1 >> 12) & 0xf);

      if (it != freq_tables[sys_num].end()) {
        Freq_Table temp_table = it->second;

        //			self.adjacent[f1] = 'rfid: %d stid:%d uplink:%f
        // tbl:%d' % (rfid, stid, (f1 + self.freq_table[table]['offset']) /
        // 1000000.0, table)
        BOOST_LOG_TRIVIAL(debug) << "\ttsbk3c Chan " << temp_table.frequency << "  " << temp_table.step;
      }
    }
  } else if (opcode == 0x3d) { // iden_up
    unsigned long iden = bitset_shift_mask(tsbk, 76, 0xf);
    unsigned long bw = bitset_shift_mask(tsbk, 67, 0x1ff);
    unsigned long toff0 = bitset_shift_mask(tsbk, 58, 0x1ff);
    unsigned long spac = bitset_shift_mask(tsbk, 48, 0x3ff);
    unsigned long freq = bitset_shift_mask(tsbk, 16, 0xffffffff);
    unsigned long toff_sign = (toff0 >> 8) & 1;
    long toff = toff0 & 0xff;

    if (toff_sign == 0) {
      toff = 0 - toff;
    }

    Freq_Table temp_table = {
        iden,          // id;
        toff * 250000, // offset;
        spac * 125,    // step;
        freq * 5,      // frequency;
        false,         // tdma;
        1,             // slots
        bw * .125};
    add_freq_table(iden, temp_table, sys_num);
    BOOST_LOG_TRIVIAL(debug) << "tsbk3d iden id " << std::dec << iden << " toff " << toff * 0.25 << " spac " << spac * 0.125 << " freq " << freq * 0.000005;
  } else {
    BOOST_LOG_TRIVIAL(debug) << "tsbk other " << std::hex << opcode;
    return messages;
  }
  messages.push_back(message);
  return messages;
}

void P25Parser::print_bitset(boost::dynamic_bitset<> &tsbk) {
  /*boost::dynamic_bitset<> bitmask(tsbk.size(), 0x3f);
     unsigned long result = (tsbk & bitmask).to_ulong();
     BOOST_LOG_TRIVIAL(debug) << tsbk << " = " << std::hex << result;*/
}

void printbincharpad(char c) {
  for (int i = 7; i >= 0; --i) {
    std::cout << ((c & (1 << i)) ? '1' : '0');
  }

  // std::cout << " | ";
}

std::vector<TrunkMessage> P25Parser::parse_message(gr::message::sptr msg, System *system) {
  std::vector<TrunkMessage> messages;

  long type = msg->type();
  int sys_num = system->get_sys_num();

  if(system->has_custom_freq_table_file() && custom_freq_table_loaded == false){
    load_freq_table(system->get_custom_freq_table_file(), sys_num);
  }

  TrunkMessage message;
  message.message_type = UNKNOWN;
  message.opcode = 255;
  message.source = -1;
  message.sys_num = sys_num;
  if (type == -2) { // # request from gui
    std::string cmd = msg->to_string();

    BOOST_LOG_TRIVIAL(debug) << "process_qmsg: command: " << cmd;

    // self.update_state(cmd, curr_time)
    messages.push_back(message);
    return messages;
  } else if (type == -1) { //	# timeout

    // self.update_state('timeout', curr_time)
    messages.push_back(message);
    return messages;
  } else if (type < 0) {
    BOOST_LOG_TRIVIAL(debug) << "unknown message type " << type;
    message.message_type = INVALID_CC_MESSAGE;
    messages.push_back(message);
    return messages;
  }

  std::string s = msg->to_string();

 if (s.length() < 2) {
    if (s.length() > 0) {
      BOOST_LOG_TRIVIAL(debug) << "[" << system->get_short_name() << "]\t P25 Parse error, s: " << s << " Len: " << s.length() << " Freq: " << format_freq(system->get_current_control_channel());
    }
    message.message_type = INVALID_CC_MESSAGE;
    messages.push_back(message);
    return messages;
  }

  // # nac is always 1st two bytes
  // ac = (ord(s[0]) << 8) + ord(s[1])
  uint8_t s0 = (int)s[0];
  uint8_t s1 = (int)s[1];
  int shift = s0 << 8;
  long nac = shift + s1;

 

  if (nac == 0xffff) {
    // # TDMA
    // self.update_state('tdma_duid%d' % type, curr_time)
    messages.push_back(message);
    return messages;
  }
  s = s.substr(2);

  BOOST_LOG_TRIVIAL(trace) << std::hex << "nac " << nac << std::dec << " type " << type << " size " << msg->to_string().length() << " mesg len: " << msg->length();
  // //" at %f state %d len %d" %(nac, type, time.time(), self.state, len(s))
  if ((type != 7) && (type != 12)) // and nac not in self.trunked_systems:
  {
    BOOST_LOG_TRIVIAL(debug) << std::hex << "NON TSBK: nac " << nac << std::dec << " type " << type << " size " << msg->to_string().length() << " mesg len: " << msg->length();
  
    /*
       if not self.configs:
     # TODO: allow whitelist/blacklist rather than blind automatic-add
        self.add_trunked_system(nac)
       else:
        return
     */
  }

  if (type == 7) { // # trunk: TSBK
    boost::dynamic_bitset<> b((s.length() + 2) * 8);

    for (unsigned int i = 0; i < s.length(); ++i) {
      unsigned char c = (unsigned char)s[i];
      b <<= 8;

      for (int j = 0; j < 8; j++) {
        if (c & 0x1) {
          b[j] = 1;
        } else {
          b[j] = 0;
        }
        c >>= 1;
      }
    }
    b <<= 16; // for missing crc

    return decode_tsbk(b, nac, sys_num);
  } else if (type == 12) { // # trunk: MBT
    std::string s1 = s.substr(0, 10);
    std::string s2 = s.substr(10);
    boost::dynamic_bitset<> header((s1.length() + 2) * 8);

    for (unsigned int i = 0; i < s1.length(); ++i) {
      unsigned char c = (unsigned char)s1[i];
      header <<= 8;

      for (int j = 0; j < 8; j++) {
        if (c & 0x1) {
          header[j] = 1;
        } else {
          header[j] = 0;
        }
        c >>= 1;
      }
    }
    header <<= 16; // for missing crc

    boost::dynamic_bitset<> mbt_data((s2.length() + 4) * 8);
    for (unsigned int i = 0; i < s2.length(); ++i) {
      unsigned char c = (unsigned char)s2[i];
      mbt_data <<= 8;

      for (int j = 0; j < 8; j++) {
        if (c & 0x1) {
          mbt_data[j] = 1;
        } else {
          mbt_data[j] = 0;
        }
        c >>= 1;
      }
    }
    mbt_data <<= 32; // for missing crc
    unsigned long fmt = bitset_shift_mask(header, 88, 0x1f);
    if (fmt != 0x17) { // only the Alternate MBT format carries the opcode in header octet 7
      BOOST_LOG_TRIVIAL(debug) << "MBT: format $" << std::hex << fmt << " not decoded";
      return messages;
    }
    unsigned long opcode = bitset_shift_mask(header, 32, 0x3f);
    unsigned long link_id = bitset_shift_mask(header, 48, 0xffffff);
    /*BOOST_LOG_TRIVIAL(debug) << "RAW  Data    " <<b;
    BOOST_LOG_TRIVIAL(debug) << "RAW  Data Length " <<s.length();*/
    BOOST_LOG_TRIVIAL(debug) << "MBT:  opcode: $" << std::hex << opcode;
    /* BOOST_LOG_TRIVIAL(debug) << "MBT  type :$" << std::hex << type << " len $" << std::hex << s1.length() << "/" << s2.length();
    BOOST_LOG_TRIVIAL(debug) <<  "MBT Header: " <<  header;
    BOOST_LOG_TRIVIAL(debug) <<  "MBT  Data   " <<  mbt_data; */
    return decode_mbt_data(opcode, header, mbt_data, link_id, nac, sys_num);
    // self.trunked_systems[nac].decode_mbt_data(opcode, header << 16, mbt_data
    // << 32)
  } else if (type == 15)
  {
    //TDU with Link Contol. Link Control words should not be seen on an active Control Channel.
    BOOST_LOG_TRIVIAL(debug) << "P25 Parser: TDULC on control channel. Retuning to next control channel.";
    message.message_type = TDULC;
  }
  messages.push_back(message);
  return messages;
}