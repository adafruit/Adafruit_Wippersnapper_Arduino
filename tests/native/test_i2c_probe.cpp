#include "components/i2c/model.h"
#include <cassert>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>

// Fail individual probe array allocations and check that every exit frees them.
static int allocations_until_failure = -1;
static size_t live_bytes = 0;
static size_t live_arrays = 0;
// Match malloc/default new's 16-byte alignment, including macOS targets where
// max_align_t itself is only 8-byte aligned.
struct alignas(16) AllocationHeader { size_t size; };

void *operator new[](size_t size, const std::nothrow_t &) noexcept {
  if (allocations_until_failure == 0)
    return nullptr;
  if (allocations_until_failure > 0)
    --allocations_until_failure;
  auto *header = static_cast<AllocationHeader *>(malloc(sizeof(AllocationHeader) + size));
  if (!header)
    return nullptr;
  header->size = size;
  live_bytes += size;
  ++live_arrays;
  return header + 1;
}

void operator delete[](void *pointer) noexcept {
  if (!pointer)
    return;
  auto *header = static_cast<AllocationHeader *>(pointer) - 1;
  live_bytes -= header->size;
  --live_arrays;
  free(header);
}

void operator delete[](void *pointer, const std::nothrow_t &) noexcept {
  operator delete[](pointer);
}

struct Request { size_t spaces; size_t addresses; bool packed; };

static ws_i2c_AddressSpace spaceAt(size_t i) {
  ws_i2c_AddressSpace space = ws_i2c_AddressSpace_init_zero;
  strcpy(space.pin_scl, "SCL");
  strcpy(space.pin_sda, "SDA");
  space.mux_address = i ? 0x70 : 0;
  space.mux_channel = i % 8;
  return space;
}

static bool encodeSpaces(pb_ostream_t *stream, const pb_field_t *field,
                          void *const *arg) {
  auto *request = static_cast<Request *>(*arg);
  for (size_t i = 0; i < request->spaces; ++i) {
    auto space = spaceAt(i);
    if (!pb_encode_tag_for_field(stream, field) ||
        !pb_encode_submessage(stream, ws_i2c_AddressSpace_fields, &space))
      return false;
  }
  return true;
}

static bool encodeAddresses(pb_ostream_t *stream, const pb_field_t *field,
                             void *const *arg) {
  auto *request = static_cast<Request *>(*arg);
  if (request->packed && request->addresses) {
    uint8_t data[1024];
    auto packed = pb_ostream_from_buffer(data, sizeof(data));
    for (size_t i = 0; i < request->addresses; ++i)
      if (!pb_encode_varint(&packed, i + 8))
        return false;
    return pb_encode_tag(stream, PB_WT_STRING, field->tag) &&
           pb_encode_string(stream, data, packed.bytes_written);
  }
  for (size_t i = 0; i < request->addresses; ++i)
    if (!pb_encode_tag_for_field(stream, field) ||
        !pb_encode_varint(stream, i + 8))
      return false;
  return true;
}

static size_t requestBytes(Request &request, uint8_t *buffer, size_t capacity) {
  ws_i2c_Probe message = ws_i2c_Probe_init_zero;
  message.address_spaces.funcs.encode = encodeSpaces;
  message.address_spaces.arg = &request;
  message.addresses.funcs.encode = encodeAddresses;
  message.addresses.arg = &request;
  auto stream = pb_ostream_from_buffer(buffer, capacity);
  assert(pb_encode(&stream, ws_i2c_Probe_fields, &message));
  return stream.bytes_written;
}

static bool decode(I2cModel &scan, I2cModel::ProbeContext &buffers,
                   const uint8_t *data, size_t size) {
  ws_i2c_Probe message = ws_i2c_Probe_init_zero;
  assert(scan.beginProbe(buffers, &message));
  auto stream = pb_istream_from_buffer(data, size);
  return pb_decode(&stream, ws_i2c_Probe_fields, &message);
}

// The old fixed buffers stored uint32_t addresses. Compare complete wire output.
struct LegacyFound { uint32_t values[MAX_PROBE_ADDRESSES]; size_t count; };
static bool encodeLegacyFound(pb_ostream_t *stream, const pb_field_t *field,
                              void *const *arg) {
  auto *found = static_cast<LegacyFound *>(*arg);
  for (size_t i = 0; i < found->count; ++i)
    if (!pb_encode_tag_for_field(stream, field) ||
        !pb_encode_varint(stream, found->values[i]))
      return false;
  return true;
}

static void assertReleased(const ws_i2c_D2B &envelope) {
  assert(live_arrays == 0 && live_bytes == 0);
  const auto *bytes = reinterpret_cast<const uint8_t *>(&envelope);
  for (size_t i = 0; i < sizeof(envelope); ++i)
    assert(bytes[i] == 0); // No callback remains pointing to released storage.
}

static void success(Request request) {
  uint8_t input[4096], actual[8192], expected[8192];
  size_t size = requestBytes(request, input, sizeof(input));
  I2cModel model;
  auto &envelope = *model.GetI2cD2B();
  memset(&envelope, 0xA5, sizeof(envelope));
  {
    auto &scan = model;
    I2cModel::ProbeContext buffers;
    assert(live_arrays == 0); // Constructing a scan reserves no heap.
    assert(!scan.EncodeProbed());
    assert(decode(scan, buffers, input, size));
    assert(scan.GetProbeAddressSpacesCount() == request.spaces);
    assert(scan.GetProbeAddressesCount() == request.addresses);
    for (size_t i = 0; i < request.addresses; ++i)
      assert(scan.GetProbeAddresses()[i] == i + 8);
    assert(scan.prepareProbeResults());
    if (request.spaces == 1 && request.addresses == 0)
      assert(live_bytes <= 256); // A one-bus scan does not reserve 16 buses.

    ws_i2c_D2B legacy = ws_i2c_D2B_init_zero;
    LegacyFound found[MAX_PROBE_SPACES] = {};
    legacy.which_payload = ws_i2c_D2B_probed_tag;
    legacy.payload.probed.results_count = request.spaces;
    for (size_t i = 0; i < request.spaces; ++i) {
      auto space = spaceAt(i);
      assert(memcmp(&scan.GetProbeAddressSpaces()[i], &space, sizeof(space)) == 0);
      auto *result = scan.GetNextProbedResult();
      assert(result);
      result->has_address_space = true;
      result->address_space = space;
      auto &old = legacy.payload.probed.results[i];
      old = *result;
      old.found_addresses.funcs.encode = encodeLegacyFound;
      old.found_addresses.arg = &found[i];
      // Include empty results and the complete non-reserved address range.
      size_t count = i % 2 ? 0 : MAX_PROBE_ADDRESSES;
      *scan.GetFoundAddressCount(i) = count;
      found[i].count = count;
      for (size_t j = 0; j < count; ++j) {
        scan.GetFoundAddressBuf(i)[j] = j + 8;
        found[i].values[j] = j + 8;
      }
    }
    assert(!scan.GetNextProbedResult());
    assert(!scan.GetFoundAddressBuf(request.spaces));
    assert(scan.EncodeProbed());
    auto a = pb_ostream_from_buffer(actual, sizeof(actual));
    auto b = pb_ostream_from_buffer(expected, sizeof(expected));
    assert(pb_encode(&a, ws_i2c_D2B_fields, &envelope));
    assert(pb_encode(&b, ws_i2c_D2B_fields, &legacy));
    assert(a.bytes_written == b.bytes_written);
    assert(memcmp(actual, expected, a.bytes_written) == 0);
    // Publish is synchronous: explicit endProbe frees memory before returning.
    scan.endProbe();
    assertReleased(envelope);
    scan.endProbe(); // Idempotent; the stack context may also call cleanup.
  }
  assertReleased(envelope);
}

int main() {
  { // Reject overlapping probes; allow reuse after explicit cleanup.
    I2cModel model, other;
    I2cModel::ProbeContext buffers, second;
    ws_i2c_Probe request = ws_i2c_Probe_init_zero;
    assert(!model.beginProbe(buffers, nullptr));
    assert(model.beginProbe(buffers, &request));
    assert(live_arrays == 0);
    assert(!model.beginProbe(second, &request));
    assert(!other.beginProbe(buffers, &request));
    model.endProbe();
    assert(model.beginProbe(buffers, &request));
    model.endProbe();
    assertReleased(*model.GetI2cD2B());
  }
  success({0, 0, false});
  for (int i = 0; i < 100; ++i)
    success({1, 0, false});
  success({16, 112, false});
  success({16, 112, true});

  for (Request request : {Request{17, 0, false}, Request{1, 113, false}}) {
    uint8_t input[4096];
    size_t size = requestBytes(request, input, sizeof(input));
    I2cModel model;
    auto &envelope = *model.GetI2cD2B();
    {
      auto &scan = model;
      I2cModel::ProbeContext buffers;
      assert(!decode(scan, buffers, input, size));
      assert(!scan.probeAllocationFailed());
    }
    assertReleased(envelope);
  }

  Request request{16, 112, false};
  uint8_t input[4096];
  size_t size = requestBytes(request, input, sizeof(input));
  I2cModel model;
  auto &envelope = *model.GetI2cD2B();
  { // A truncated request must release partially decoded arrays.
    auto &scan = model;
    I2cModel::ProbeContext buffers;
    assert(!decode(scan, buffers, input, size - 1));
  }
  assertReleased(envelope);

  int failures = 0;
  for (int fail_after = 0; fail_after < 20; ++fail_after) {
    allocations_until_failure = fail_after;
    bool ok;
    {
      auto &scan = model;
      I2cModel::ProbeContext buffers;
      ok = decode(scan, buffers, input, size) && scan.prepareProbeResults();
      if (!ok) {
        assert(scan.probeAllocationFailed());
        ++failures;
      }
    }
    assertReleased(envelope);
    if (ok)
      break;
  }
  allocations_until_failure = -1;
  assert(failures >= 10);
  success({1, 0, false}); // A later scan still works after allocation failures.
  printf("PASS: repeated scans, wire compatibility, bounds, malformed input, "
         "%d allocation failure points, and cleanup\n", failures);
}
