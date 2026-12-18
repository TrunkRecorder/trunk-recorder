#include "system_impl.h"
#include "system.h"
#include "../formatter.h"
#include <ctime>
#include <fstream>
#include <sstream>

System *System::make(int sys_num) {
  return (System *)new System_impl(sys_num);
}

std::string System_impl::get_api_key() {
  return this->api_key;
}

void System_impl::set_api_key(std::string api_key) {
  this->api_key = api_key;
}

std::string System_impl::get_bcfy_api_key() {
  return this->bcfy_api_key;
}

void System_impl::set_bcfy_api_key(std::string bcfy_api_key) {
  this->bcfy_api_key = bcfy_api_key;
}

int System_impl::get_bcfy_system_id() {
  return this->bcfy_system_id;
}

void System_impl::set_bcfy_system_id(int bcfy_system_id) {
  this->bcfy_system_id = bcfy_system_id;
}

std::string System_impl::get_short_name() {
  return this->short_name;
}

void System_impl::set_short_name(std::string short_name) {
  this->short_name = short_name;
}

std::string System_impl::get_upload_script() {
  return this->upload_script;
}

void System_impl::set_upload_script(std::string script) {
  this->upload_script = script;
}

bool System_impl::get_compress_wav() {
  return this->compress_wav;
}

void System_impl::set_compress_wav(bool compress) {
  this->compress_wav = compress;
}

std::string System_impl::get_audio_bitrate() {
  return this->audio_bitrate;
}

void System_impl::set_audio_bitrate(std::string bitrate) {
  this->audio_bitrate = bitrate;
}

bool System_impl::get_audio_postprocess_enabled() {
  return this->audio_postprocess_enabled;
}

void System_impl::set_audio_postprocess_enabled(bool enabled) {
  this->audio_postprocess_enabled = enabled;
}

int System_impl::get_audio_highpass_hz() {
  return this->audio_highpass_hz;
}

void System_impl::set_audio_highpass_hz(int hz) {
  this->audio_highpass_hz = hz;
}

int System_impl::get_audio_lowpass_hz() {
  return this->audio_lowpass_hz;
}

void System_impl::set_audio_lowpass_hz(int hz) {
  this->audio_lowpass_hz = hz;
}

int System_impl::get_audio_bandreject_hz() {
  return this->audio_bandreject_hz;
}

void System_impl::set_audio_bandreject_hz(int hz) {
  this->audio_bandreject_hz = hz;
}

int System_impl::get_audio_bandreject_width_hz() {
  return this->audio_bandreject_width_hz;
}

void System_impl::set_audio_bandreject_width_hz(int hz) {
  this->audio_bandreject_width_hz = hz;
}

bool System_impl::get_audio_loudnorm() {
  return this->audio_loudnorm;
}

void System_impl::set_audio_loudnorm(bool enabled) {
  this->audio_loudnorm = enabled;
}

bool System_impl::get_audio_loudnorm_two_pass() {
  return this->audio_loudnorm_two_pass;
}

void System_impl::set_audio_loudnorm_two_pass(bool enabled) {
  this->audio_loudnorm_two_pass = enabled;
}

double System_impl::get_audio_loudnorm_i() {
  return this->audio_loudnorm_i;
}

void System_impl::set_audio_loudnorm_i(double value) {
  this->audio_loudnorm_i = value;
}

double System_impl::get_audio_loudnorm_tp() {
  return this->audio_loudnorm_tp;
}

void System_impl::set_audio_loudnorm_tp(double value) {
  this->audio_loudnorm_tp = value;
}

double System_impl::get_audio_loudnorm_lra() {
  return this->audio_loudnorm_lra;
}

void System_impl::set_audio_loudnorm_lra(double value) {
  this->audio_loudnorm_lra = value;
}

std::string System_impl::get_audio_ffmpeg_filter() {
  return this->audio_ffmpeg_filter;
}

void System_impl::set_audio_ffmpeg_filter(std::string filter) {
  this->audio_ffmpeg_filter = filter;
}

bool System_impl::get_audio_output_raw_audio() {
  return this->audio_output_raw_audio;
}

void System_impl::set_audio_output_raw_audio(bool enabled) {
  this->audio_output_raw_audio = enabled;
}

double System_impl::get_min_duration() {
  return this->min_call_duration;
}

void System_impl::set_min_duration(double duration) {
  this->min_call_duration = duration;
}

double System_impl::get_max_duration() {
  return this->max_call_duration;
}

void System_impl::set_max_duration(double duration) {
  this->max_call_duration = duration;
}

double System_impl::get_min_tx_duration() {
  return this->min_transmission_duration;
}

void System_impl::set_min_tx_duration(double duration) {
  this->min_transmission_duration = duration;
}

System_impl::System_impl(int sys_num) {
  this->sys_num = sys_num;
  sys_id = 0;
  wacn = 0;
  nac = 0;
  sys_rfss = 0;
  sys_site_id = 0;
  current_control_channel = 0;
  xor_mask_len = 0;
  xor_mask = NULL;
  // Setup the talkgroups from the CSV file
  talkgroups = new Talkgroups();
  // Setup the unit tags from the CSV file
  unit_tags = new UnitTags();
  talkgroup_patches = {};
  d_hideEncrypted = false;
  d_monitorEncrypted = false;
  d_hideUnknown = false;
  d_mdc_enabled = false;
  d_fsync_enabled = false;
  d_star_enabled = false;
  d_tps_enabled = false;
  qpsk_gain_mu = 0.025;
  qpsk_costas_loop_bw = 0.008;
  retune_attempts = 0;
  message_count = 0;
  decode_rate = 0;
  dmr_rest_lcn = -1;
  dmr_variant = "";
  msg_queue = gr::msg_queue::make(100);
  audio_postprocess_enabled = false;
  audio_highpass_hz = 0;
  audio_lowpass_hz = 0;
  audio_bandreject_hz = 0;
  audio_bandreject_width_hz = 0;
  audio_loudnorm = false;
  audio_loudnorm_two_pass = true;
  audio_loudnorm_i = -16.0;
  audio_loudnorm_tp = -0.1;
  audio_loudnorm_lra = 11.0;
  audio_ffmpeg_filter = "";
  audio_output_raw_audio = false;
}

void System_impl::set_xor_mask(unsigned long sys_id, unsigned long wacn, unsigned long nac) {
  if (sys_id && wacn && nac) {
    this->sys_id = sys_id;
    this->wacn = wacn;
    this->nac = nac;
    BOOST_LOG_TRIVIAL(info) << "Setting XOR Mask: System_impl ID " << std::dec << sys_id << " WACN: " << wacn << " NAC: " << nac << std::dec;
    if (sys_id && wacn && nac) {
      lfsr = new p25p2_lfsr(nac, sys_id, wacn);
      xor_mask = lfsr->getXorChars(xor_mask_len);

      BOOST_LOG_TRIVIAL(info) << "XOR Mask len: " << xor_mask_len;
      for (unsigned i = 0; i < xor_mask_len; i++) {
        std::cout << (short)xor_mask[i] << ", ";
      }
    }
  }
}
bool System_impl::update_status(TrunkMessage message) {
  if (!sys_id || !wacn || !nac) {
    sys_id = message.sys_id;
    wacn = message.wacn;
    nac = message.nac;
    BOOST_LOG_TRIVIAL(info) << "[" << short_name << "]\tDecoding System ID "
                            << std::hex << std::uppercase << message.sys_id << " WACN: "
                            << std::hex << std::uppercase << message.wacn << " NAC: " << std::hex << std::uppercase << message.nac;
    if (sys_id && wacn && nac) {
      lfsr = new p25p2_lfsr(nac, sys_id, wacn);
      xor_mask = lfsr->getXorChars(xor_mask_len);
      /*
     BOOST_LOG_TRIVIAL(info) << "XOR Mask len: " << xor_mask_len;
     for (unsigned i=0; i<xor_mask_len; i++) {
       std::cout << (short)xor_mask[i] << ", ";
     }*/
    }
    return true;
  }
  return false;
}

bool System_impl::update_sysid(TrunkMessage message) {
  if (!sys_rfss || !sys_site_id) {
    sys_rfss = message.sys_rfss;
    sys_site_id = message.sys_site_id;
    BOOST_LOG_TRIVIAL(info) << "[" << short_name << "]\tDecoding System Site"
                            << " RFSS: " << std::setw(3) << std::setfill('0') << message.sys_rfss
                            << " SITE ID: " << std::setw(3) << std::setfill('0') << message.sys_site_id
                            << " (" << std::setw(3) << std::setfill('0') << message.sys_rfss << "-" << std::setw(3) << std::setfill('0') << message.sys_site_id << ")";
    return true;
  }
  return false;
}

 gr::msg_queue::sptr System_impl::get_msg_queue() {
  return msg_queue;
 }
 
const char *System_impl::get_xor_mask() {
  return xor_mask;
}

int System_impl::get_sys_num() {
  return this->sys_num;
}

unsigned long System_impl::get_sys_id() {
  return this->sys_id;
}

unsigned long System_impl::get_nac() {
  return this->nac;
}

unsigned long System_impl::get_wacn() {
  return this->wacn;
}

int System_impl::get_sys_rfss(){
  return this->sys_rfss;
}

int System_impl::get_sys_site_id(){
  return this->sys_site_id;
}

bool System_impl::get_call_log() {
  return this->call_log;
}

void System_impl::set_call_log(bool call_log) {
  this->call_log = call_log;
}

void System_impl::set_squelch_db(double s) {
  squelch_db = s;
}

double System_impl::get_squelch_db() {
  return squelch_db;
}

void System_impl::set_tau(float t){
  tau = t;
}

float System_impl::get_tau() const{
  return tau;
}

void System_impl::set_filter_width(double filter_width) {
  this->filter_width = filter_width;
}

double System_impl::get_filter_width() {
  return filter_width;
}

void System_impl::set_max_dev(int max_dev) {
  this->max_dev = max_dev;
}

int System_impl::get_max_dev() {
  return max_dev;
}

void System_impl::set_analog_levels(double r) {
  analog_levels = r;
}

double System_impl::get_analog_levels() {
  return analog_levels;
}

void System_impl::set_digital_levels(double r) {
  digital_levels = r;
}

double System_impl::get_digital_levels() {
  return digital_levels;
}

void System_impl::set_qpsk_mod(bool m) {
  qpsk_mod = m;
}

bool System_impl::get_qpsk_mod() {
  return qpsk_mod;
}

void System_impl::set_qpsk_gain_mu(double g) {
  qpsk_gain_mu = g;
}

double System_impl::get_qpsk_gain_mu() {
  return qpsk_gain_mu;
}

void System_impl::set_qpsk_costas_loop_bw(double bw) {
  qpsk_costas_loop_bw = bw;
}

double System_impl::get_qpsk_costas_loop_bw() {
  return qpsk_costas_loop_bw;
}

void System_impl::set_mdc_enabled(bool b) { d_mdc_enabled = b; };
void System_impl::set_fsync_enabled(bool b) { d_fsync_enabled = b; };
void System_impl::set_star_enabled(bool b) { d_star_enabled = b; };
void System_impl::set_tps_enabled(bool b) { d_tps_enabled = b; }

bool System_impl::get_mdc_enabled() { return d_mdc_enabled; };
bool System_impl::get_fsync_enabled() { return d_fsync_enabled; };
bool System_impl::get_star_enabled() { return d_star_enabled; };
bool System_impl::get_tps_enabled() { return d_tps_enabled; };

bool System_impl::get_audio_archive() {
  return this->audio_archive;
}

void System_impl::set_audio_archive(bool audio_archive) {
  this->audio_archive = audio_archive;
}

bool System_impl::get_transmission_archive() {
  return this->transmission_archive;
}

void System_impl::set_transmission_archive(bool transmission_archive) {
  this->transmission_archive = transmission_archive;
}

bool System_impl::get_record_unknown() {
  return this->record_unknown;
}

void System_impl::set_record_unknown(bool unknown) {
  this->record_unknown = unknown;
}

std::string System_impl::get_system_type() {
  return this->system_type;
}

void System_impl::set_system_type(std::string sys_type) {
  this->system_type = sys_type;
}

std::string System_impl::get_talkgroups_file() {
  return this->talkgroups_file;
}

std::string System_impl::get_unit_tags_file() {
  return this->unit_tags_file;
}

void System_impl::set_channel_file(std::string channel_file) {
  BOOST_LOG_TRIVIAL(info) << "Loading Talkgroups...";
  this->channel_file = channel_file;
  this->talkgroups->load_channels(sys_num, channel_file);
  for (auto& tg : this->get_talkgroups()) {
    this->add_channel(tg->freq);
  }
}

bool System_impl::has_channel_file() {
  if (this->channel_file.length() > 0) {
    return true;
  } else {
    return false;
  }
}

void System_impl::set_talkgroups_file(std::string talkgroups_file) {
  BOOST_LOG_TRIVIAL(info) << "Loading Talkgroups...";
  this->talkgroups_file = talkgroups_file;
  this->talkgroups->load_talkgroups(sys_num, talkgroups_file);
}

void System_impl::set_unit_tags_file(std::string unit_tags_file) {
  BOOST_LOG_TRIVIAL(info) << "Loading Unit Tags...";
  this->unit_tags_file = unit_tags_file;
  this->unit_tags->load_unit_tags(unit_tags_file);
}

void System_impl::set_unit_tags_ota_file(std::string unit_tags_ota_file) {
  this->unit_tags_ota_file = unit_tags_ota_file;
  this->unit_tags->load_unit_tags_ota(unit_tags_ota_file);
}

std::string System_impl::get_unit_tags_ota_file() {
  return this->unit_tags_ota_file;
}

void System_impl::set_unit_tags_mode(std::string mode) {
  this->unit_tags_mode = mode;
  if (mode == "ota" || mode == "OTA") {
    this->unit_tags->set_mode(TAG_OTA_FIRST);
  } else if (mode == "user_only") {
    this->unit_tags->set_mode(TAG_USER_ONLY);
  } else if (mode == "none") {
    this->unit_tags->set_mode(TAG_NONE);
  } else {
    this->unit_tags->set_mode(TAG_USER_FIRST);
  }
}

std::string System_impl::get_unit_tags_mode() {
  return this->unit_tags_mode;
}

void System_impl::set_custom_freq_table_file(std::string custom_freq_table_file) {
  this->custom_freq_table_file = custom_freq_table_file;
}

std::string System_impl::get_custom_freq_table_file(){
  return this->custom_freq_table_file;
}

bool System_impl::has_custom_freq_table_file() {
    if (this->custom_freq_table_file.length() > 0) {
    return true;
  } else {
    return false;
  }
}

static std::string trim_csv_field(std::string field) {
  const char *ws = " \t\r\n";
  field.erase(0, field.find_first_not_of(ws));
  field.erase(field.find_last_not_of(ws) + 1);
  return field;
}

// Splits one CSV line; a field in double quotes may hold commas, and "" inside it is a quote.
static std::vector<std::string> split_csv_line(const std::string &line) {
  std::vector<std::string> fields;
  std::string field;
  bool quoted = false;
  for (size_t i = 0; i < line.size(); i++) {
    char c = line[i];
    if (quoted) {
      if (c == '"' && i + 1 < line.size() && line[i + 1] == '"') {
        field += '"';
        i++;
      } else if (c == '"') {
        quoted = false;
      } else {
        field += c;
      }
    } else if (c == '"') {
      quoted = true;
    } else if (c == ',') {
      fields.push_back(trim_csv_field(field));
      field.clear();
    } else {
      field += c;
    }
  }
  fields.push_back(trim_csv_field(field));
  return fields;
}

// knownSitesFile: a CSV whose first three columns are RFSS, SITEID (decimal) and NAME; any further
// columns are ignored. A header row, blank lines and lines starting with # are skipped.
void System_impl::set_known_sites_file(std::string known_sites_file) {
  this->known_sites_file = known_sites_file;
  known_sites.clear();

  std::ifstream in(known_sites_file);
  if (!in.is_open()) {
    BOOST_LOG_TRIVIAL(error) << "[" << short_name << "]\tUnable to open Known Sites File: " << known_sites_file;
    return;
  }

  std::string line;
  int line_num = 0;
  while (std::getline(in, line)) {
    line_num++;
    std::string trimmed = trim_csv_field(line);
    if (trimmed.empty() || trimmed[0] == '#') {
      continue;
    }

    std::vector<std::string> fields = split_csv_line(line);
    if (fields.size() < 3) {
      BOOST_LOG_TRIVIAL(error) << "[" << short_name << "]\tKnown Sites File line " << line_num << " needs RFSS,SITEID,NAME: " << trimmed;
      continue;
    }

    try {
      size_t rfss_end = 0, site_end = 0;
      int rfss = std::stoi(fields[0], &rfss_end);
      int site_id = std::stoi(fields[1], &site_end);
      if (rfss_end != fields[0].size() || site_end != fields[1].size()) {
        throw std::invalid_argument("not a number");
      }
      known_sites[std::make_pair(rfss, site_id)] = fields[2];
    } catch (const std::exception &) {
      if (line_num == 1) {
        continue; // header row
      }
      BOOST_LOG_TRIVIAL(error) << "[" << short_name << "]\tKnown Sites File line " << line_num << " has a non-numeric RFSS or SITEID: " << trimmed;
    }
  }

  BOOST_LOG_TRIVIAL(info) << "[" << short_name << "]\tLoaded " << known_sites.size() << " known sites from " << known_sites_file;
}

void System_impl::update_neighbor_site(TrunkMessage message) {
  unsigned long neighbor_sys_id = message.neighbor_sys_id ? message.neighbor_sys_id : get_sys_id();
  int rfss = static_cast<int>(message.neighbor_rfss);
  int site_id = static_cast<int>(message.neighbor_site_id);
  auto key = std::make_tuple(neighbor_sys_id, rfss, site_id);

  Neighbor_Site &site = neighbor_sites[key];
  site.sys_id = neighbor_sys_id;
  site.rfss = rfss;
  site.site_id = site_id;
  if (message.freq) { // keep the last known frequency if the band plan isn't known yet
    site.freq = message.freq;
  }
  site.last_seen = time(NULL);
}

// One line per neighbor heard in the last 15 minutes, for the periodic status output. Sites not
// in knownSitesFile (or all of them, with no file) are marked in yellow; colors are stripped by the
// log sinks when logColor turns them off.
std::vector<std::string> System_impl::get_neighbor_site_lines() {
  const std::time_t max_age = 15 * 60;
  std::time_t now = time(NULL);
  std::vector<std::string> lines;

  for (auto it = neighbor_sites.begin(); it != neighbor_sites.end();) {
    if (now - it->second.last_seen > max_age) {
      it = neighbor_sites.erase(it);
      continue;
    }
    const Neighbor_Site &site = it->second;
    std::ostringstream os;
    os << "[" << short_name << "]	Neighbor Site: " << std::setfill('0') << std::setw(3) << site.rfss << "-" << std::setw(3) << site.site_id << std::setfill(' ');
    if (site.sys_id != get_sys_id()) {
      os << " (SysID " << std::hex << std::uppercase << site.sys_id << std::dec << std::nouppercase << ")";
    }
    os << "	CC: ";
    if (site.freq) {
      os << format_freq(site.freq);
    } else {
      os << "unknown";
    }
    auto known = known_sites.find(std::make_pair(site.rfss, site.site_id));
    if (known != known_sites.end()) {
      os << "	" << known->second;
    } else {
      os << "	" << Color::YEL << "Unknown Site" << Color::RST;
    }
    lines.push_back(os.str());
    ++it;
  }
  return lines;
}

Source *System_impl::get_source() {
  return this->source;
}

void System_impl::set_source(Source *s) {
  this->source = s;
}

Talkgroup *System_impl::find_talkgroup(long tg_number) {
  return talkgroups->find_talkgroup(sys_num, tg_number);
}

Talkgroup *System_impl::find_talkgroup_by_freq(double freq) {
  return talkgroups->find_talkgroup_by_freq(sys_num, freq);
}
std::string System_impl::find_unit_tag(long unitID) {
  return unit_tags->find_unit_tag(unitID);
}
std::string System_impl::find_unit_tag_ota(long unitID) {
  return unit_tags->find_unit_tag_ota(unitID);
}

std::vector<double> System_impl::get_channels() {
  return channels;
}

std::vector<Talkgroup *> System_impl::get_talkgroups() {
  return talkgroups->get_talkgroups();
}

std::vector<UnitTag *> System_impl::get_unit_tags() {
  if (unit_tags) {
    return unit_tags->get_unit_tags();
  }
  return std::vector<UnitTag *>();
}

std::vector<UnitTagOTA *> System_impl::get_unit_tags_ota() {
  if (unit_tags) {
    return unit_tags->get_unit_tags_ota();
  }
  return std::vector<UnitTagOTA *>();
}

int System_impl::channel_count() {
  return channels.size();
}

void System_impl::add_conventional_recorder(analog_recorder_sptr rec) {
  conventional_recorders.push_back(rec);
}
std::vector<analog_recorder_sptr> System_impl::get_conventional_recorders() {
  return conventional_recorders;
}

void System_impl::add_conventionalP25_recorder(p25_recorder_sptr rec) {
  conventionalP25_recorders.push_back(rec);
}

void System_impl::add_conventionalDMR_recorder(dmr_recorder_sptr rec) {
  conventionalDMR_recorders.push_back(rec);
}

void System_impl::add_conventionalSIGMF_recorder(sigmf_recorder_sptr rec) {
  conventionalSIGMF_recorders.push_back(rec);
}

std::vector<sigmf_recorder_sptr> System_impl::get_conventionalSIGMF_recorders() {
  return conventionalSIGMF_recorders;
}

std::vector<p25_recorder_sptr> System_impl::get_conventionalP25_recorders() {
  return conventionalP25_recorders;
}

std::vector<dmr_recorder_sptr> System_impl::get_conventionalDMR_recorders() {
  return conventionalDMR_recorders;
}

void System_impl::add_channel(double channel) {
  if (channels.size() == 0) {
    channels.push_back(channel);
  } else {
    if (std::find(channels.begin(), channels.end(), channel) == channels.end()) {
      channels.push_back(channel);
    }
  }
}

int System_impl::control_channel_count() {
  return control_channels.size();
}

std::vector<double> System_impl::get_control_channels() {
  return control_channels;
}

int System_impl::get_message_count() {
  return message_count;
}
void System_impl::set_message_count(int count) {
  message_count = count;
}

void System_impl::set_decode_rate(int rate) {
  decode_rate = rate;
}

int System_impl::get_decode_rate() {
  return decode_rate;
}

void System_impl::add_control_channel(double control_channel) {
  if (control_channels.size() == 0) {
    control_channels.push_back(control_channel);
  } else {
    if (std::find(control_channels.begin(), control_channels.end(),
                  control_channel) == control_channels.end()) {
      control_channels.push_back(control_channel);
    }
  }
}

double System_impl::get_current_control_channel() {
  return this->control_channels[current_control_channel];
}

double System_impl::get_next_control_channel() {
  current_control_channel++;
  if (current_control_channel >= control_channels.size()) {
    current_control_channel = 0;
  }
  return this->control_channels[current_control_channel];
}

void System_impl::set_conversation_mode(bool mode) {
  this->conversation_mode = mode;
}

bool System_impl::get_conversation_mode() {
  return this->conversation_mode;
}

void System_impl::set_bandplan(std::string bandplan) {
  this->bandplan = bandplan;
}

std::string System_impl::get_bandplan() {
  return this->bandplan;
}

void System_impl::set_bandfreq(int freq) {
  this->bandfreq = freq;
}

int System_impl::get_bandfreq() {
  return this->bandfreq;
}

void System_impl::set_bandplan_high(double high) {
  this->bandplan_high = high;
}

double System_impl::get_bandplan_high() {
  return this->bandplan_high / 1000000;
}

void System_impl::set_bandplan_base(double base) {
  this->bandplan_base = base;
}

double System_impl::get_bandplan_base() {
  return this->bandplan_base / 1000000;
}

void System_impl::set_bandplan_spacing(double space) {
  this->bandplan_spacing = space / 1000000;
}

double System_impl::get_bandplan_spacing() {
  return this->bandplan_spacing;
}

void System_impl::set_bandplan_offset(int offset) {
  this->bandplan_offset = offset;
}

int System_impl::get_bandplan_offset() {
  return this->bandplan_offset;
}

void System_impl::set_talkgroup_display_format(TalkgroupDisplayFormat format) {
  talkgroup_display_format = format;
}

TalkgroupDisplayFormat System_impl::get_talkgroup_display_format() {
  return talkgroup_display_format;
}

bool System_impl::get_hideEncrypted() {
  return d_hideEncrypted;
}
void System_impl::set_hideEncrypted(bool hideEncrypted) {
  d_hideEncrypted = hideEncrypted;
}
bool System_impl::get_monitorEncrypted() {
  return d_monitorEncrypted;
}
void System_impl::set_monitorEncrypted(bool monitorEncrypted) {
  d_monitorEncrypted = monitorEncrypted;
}

bool System_impl::get_hideUnknown() {
  return d_hideUnknown;
}

void System_impl::set_hideUnknown(bool hideUnknown) {
  d_hideUnknown = hideUnknown;
}

int System_impl::get_freq_error() {
  if (p25_trunking) {
    return p25_trunking->get_freq_error();
  } else if (smartnet_trunking) {
    return smartnet_trunking->get_freq_error();
  }
  return 0;
}

void System_impl::finetune_control_freq(double f) {
  if (p25_trunking) {
    p25_trunking->finetune_control_freq(f);
  } else if (smartnet_trunking) {
    smartnet_trunking->finetune_control_freq(f);
  }
}

int System_impl::get_autotune_offset() {
  if (p25_trunking) {
    return p25_trunking->autotune_offset;
  } else if (smartnet_trunking) {
    return smartnet_trunking->autotune_offset;
  }
  return 0;
}

void System_impl::set_autotune_offset(int offset) {
  if (p25_trunking) {
    p25_trunking->autotune_offset = offset;
  } else if (smartnet_trunking) {
    smartnet_trunking->autotune_offset = offset;
  }
}

boost::property_tree::ptree System_impl::get_stats() {
  boost::property_tree::ptree system_node;
  system_node.put("id", this->get_sys_num());
  system_node.put("name", this->get_short_name());
  system_node.put("type", this->get_system_type());
  system_node.put("sysid", this->get_sys_id());
  system_node.put("wacn", this->get_wacn());
  system_node.put("nac", this->get_nac());

  return system_node;
}

boost::property_tree::ptree System_impl::get_stats_current(float timeDiff) {
  boost::property_tree::ptree system_node;
  system_node.put("id", this->get_sys_num());
  system_node.put("decoderate", this->message_count / timeDiff);

  return system_node;
}

std::vector<unsigned long> System_impl::get_talkgroup_patch(unsigned long talkgroup) {
  // Given a single TGID, return a vector of TGIDs that are part of the same patch
  std::vector<unsigned long> patched_tgids;
  BOOST_FOREACH (auto &patch, talkgroup_patches) {
    if (patch.second.find(talkgroup) != patch.second.end()) {
      // talkgroup passed in is part of this patch, so add all talkgroups from this patch to our output vector
      BOOST_FOREACH (auto &patch_element, patch.second) {
        patched_tgids.push_back(patch_element.first);
      }
    }
  }
  return patched_tgids;
}

void System_impl::update_active_talkgroup_patches(PatchData patch_data) {
  std::time_t update_time = std::time(nullptr);

  if (talkgroup_patches.find(patch_data.sg) == talkgroup_patches.end()) {
    BOOST_LOG_TRIVIAL(debug) << "tsbk00\tNew Motorola patch fround, \tsg: " << patch_data.sg << "\tga1: " << patch_data.ga1 << "\tga2: " << patch_data.ga2 << "\tga3: " << patch_data.ga3;
  }

  // The patch is keyed by its supergroup, and holds the supergroup and every talkgroup patched into it
  std::map<unsigned long, std::time_t> &patch = talkgroup_patches[patch_data.sg];
  for (unsigned long tgid : {patch_data.sg, patch_data.ga1, patch_data.ga2, patch_data.ga3}) {
    if (tgid != 0) {
      patch[tgid] = update_time;
    }
  }
}

void System_impl::delete_talkgroup_patch(PatchData patch_data) {
  auto patch = talkgroup_patches.find(patch_data.sg);

  if (patch == talkgroup_patches.end()) {
    return;
  }

  // The supergroup's own entry stays, even when the message repeats the supergroup in an unused slot
  for (unsigned long tgid : {patch_data.ga1, patch_data.ga2, patch_data.ga3}) {
    if (tgid != patch_data.sg) {
      patch->second.erase(tgid);
    }
  }

  // Nothing is patched into the supergroup any more, so the patch is over
  if ((patch->second.size() == 0) || ((patch->second.size() == 1) && (patch->second.count(patch_data.sg) == 1))) {
    BOOST_LOG_TRIVIAL(debug) << "Removing patch with sg id " << patch_data.sg << ", its last talkgroup was deleted";
    talkgroup_patches.erase(patch);
  }
}

void System_impl::clear_stale_talkgroup_patches() {
  std::vector<unsigned long> stale_patches;

  BOOST_FOREACH (auto &patch, talkgroup_patches) {
    // patch.first (map key) is supergroup TGID, patch.second (map value) is the map of all TGIDs in this patch and associated timestamps
    std::vector<unsigned long> stale_talkgroups;
    BOOST_FOREACH (auto &patch_element, patch.second) {
      // patch_element.first (map key) is TGID, patch.second (map value) is the timestamp
      if (std::time(nullptr) - patch_element.second >= 10) { // 10 second hard coded timeout for now
        stale_talkgroups.push_back(patch_element.first);     // add this tgid to the list that we'll delete from this patch since it's expired
      }
    }
    BOOST_FOREACH (auto &stale_talkgroup, stale_talkgroups) {
      BOOST_LOG_TRIVIAL(debug) << "Going to remove stale TGID " << stale_talkgroup << "from patch with sg id " << patch.first;
      patch.second.erase(stale_talkgroup);
    }
    if (patch.second.size() == 0) {
      stale_patches.push_back(patch.first); // This patch is not empty, so add it to the list of patches we'll delete
    }
  }
  BOOST_FOREACH (auto &stale_patch, stale_patches) {
    BOOST_LOG_TRIVIAL(debug) << "Going to remove entire patch with sg id " << stale_patch;
    talkgroup_patches.erase(stale_patch);
  }

  // Print out all active patches to the console
  BOOST_LOG_TRIVIAL(debug) << "Found " << talkgroup_patches.size() << " active talkgroup patches:";
  BOOST_FOREACH (auto &patch, talkgroup_patches) {
    std::string printstring;
    BOOST_FOREACH (auto &patch_element, patch.second) {
      printstring += " ";
      printstring += std::to_string(patch_element.first);
    }
    BOOST_LOG_TRIVIAL(debug) << "Active Patch of TGIDs" << printstring;
  }
}

void System_impl::print_active_talkgroup_patches() {
  // Print out all active patches to the console
  BOOST_LOG_TRIVIAL(info) << "[ " << short_name << " ] " << talkgroup_patches.size() << " active talkgroup patches:";
  BOOST_FOREACH (auto &patch, talkgroup_patches) {
    std::string printstring = " - ";
    BOOST_FOREACH (auto &patch_element, patch.second) {
      printstring += " ";
      printstring += std::to_string(patch_element.first);
    }
    BOOST_LOG_TRIVIAL(info) << "Active Patch of TGIDs" << printstring;
  }

}

bool System_impl::get_multiSite() {
  return d_multiSite;
}
void System_impl::set_multiSite(bool multiSite) {
  d_multiSite = multiSite;
}

std::string System_impl::get_multiSiteSystemName() {
  return d_multiSiteSystemName;
}

void System_impl::set_multiSiteSystemName(std::string multiSiteSystemName) {
  d_multiSiteSystemName = multiSiteSystemName;
}

unsigned long System_impl::get_multiSiteSystemNumber() {
  return d_multiSiteSystemNumber;
}

void System_impl::set_multiSiteSystemNumber(unsigned long multiSiteSystemNumber) {
  d_multiSiteSystemNumber = multiSiteSystemNumber;
}

std::string System_impl::get_filename_format() {
  return this->filename_format;
}

void System_impl::set_filename_format(std::string format) {
  this->filename_format = format;
}

void System_impl::add_lcn_freq(int lcn, double freq) {
  lcn_freq_table[lcn] = freq;
}

double System_impl::get_lcn_freq(int lcn) {
  auto it = lcn_freq_table.find(lcn);
  if (it == lcn_freq_table.end()) return 0;
  return it->second;
}

size_t System_impl::lcn_count() {
  return lcn_freq_table.size();
}

double System_impl::next_unmapped_channel() {
  // Return the first freq in `channels` that isn't already in lcn_freq_table.
  // Used by DmrParser when a grant arrives for an LCN we haven't yet seen and
  // the user gave us a candidate channel list instead of an explicit lcnTable.
  for (double freq : channels) {
    bool mapped = false;
    for (auto &kv : lcn_freq_table) {
      if (kv.second == freq) {
        mapped = true;
        break;
      }
    }
    if (!mapped) return freq;
  }
  return 0;
}

void System_impl::set_dmr_rest_lcn(int lcn) {
  dmr_rest_lcn = lcn;
}

int System_impl::get_dmr_rest_lcn() {
  return dmr_rest_lcn;
}

void System_impl::set_dmr_variant(const std::string &v) {
  // First fingerprint wins — log when we change to flag anomalies.
  if (!dmr_variant.empty() && dmr_variant != v) {
    BOOST_LOG_TRIVIAL(warning) << "[" << short_name << "] DMR variant fingerprint changed: "
                               << dmr_variant << " -> " << v;
  }
  dmr_variant = v;
}

std::string System_impl::get_dmr_variant() {
  return dmr_variant;
}