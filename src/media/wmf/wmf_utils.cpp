#include "wmf_utils.h"

#include <cstring>
#include <limits>

#include "minirtc.h"

namespace minirtc::wmf {

CodecThread::CodecThread() {
  std::promise<HRESULT> started;
  auto result = started.get_future();
  thread_ = std::thread([this, &started] {
    const HRESULT com = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    const HRESULT mf = SUCCEEDED(com) ? MFStartup(MF_VERSION) : com;
    started.set_value(mf);
    for (;;) {
      WorkItem* item = nullptr;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [this] { return stopping_ || head_ != nullptr; });
        if (!head_ && stopping_) break;
        item = head_;
        head_ = item->next;
        if (!head_) tail_ = nullptr;
        item->next = nullptr;
      }
      item->invoke(item->context);
      {
        std::lock_guard<std::mutex> done_lock(item->done_mutex);
        item->done = true;
        item->done_cv.notify_one();
      }
    }
    if (SUCCEEDED(mf)) MFShutdown();
    if (SUCCEEDED(com)) CoUninitialize();
  });
  status_ = result.get();
}

void CodecThread::Enqueue(WorkItem* item) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    item->next = nullptr;
    if (tail_) {
      tail_->next = item;
    } else {
      head_ = item;
    }
    tail_ = item;
  }
  ready_.notify_one();
}

CodecThread::~CodecThread() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  ready_.notify_one();
  thread_.join();
}

HRESULT FillSampleBuffer(IMFSample* sample, IMFMediaBuffer* buffer,
                         const uint8_t* data, size_t size, LONGLONG time,
                         LONGLONG duration,
                         const MiniRtcNativeVideoFrame* native_nv12) {
  if (!sample || !buffer || (!data && !native_nv12) || !size ||
      size > std::numeric_limits<DWORD>::max())
    return E_INVALIDARG;
  BYTE* destination = nullptr;
  HRESULT hr = buffer->Lock(&destination, nullptr, nullptr);
  if (FAILED(hr)) return hr;
  if (native_nv12) {
    hr = native_nv12->copy_to_nv12(native_nv12->owner, destination, size) == 0
             ? S_OK
             : E_FAIL;
  } else {
    std::memcpy(destination, data, size);
  }
  const HRESULT unlock_hr = buffer->Unlock();
  if (FAILED(hr)) return hr;
  if (FAILED(unlock_hr)) return unlock_hr;
  hr = buffer->SetCurrentLength(static_cast<DWORD>(size));
  if (FAILED(hr)) return hr;
  hr = sample->SetSampleTime(time);
  if (FAILED(hr)) return hr;
  return sample->SetSampleDuration(duration);
}

HRESULT CreateSample(const uint8_t* data, size_t size, LONGLONG time,
                     LONGLONG duration, ComPtr<IMFSample>& sample,
                     const MiniRtcNativeVideoFrame* native_nv12) {
  sample.Reset();
  if ((!data && !native_nv12) || !size || size > std::numeric_limits<DWORD>::max())
    return E_INVALIDARG;
  ComPtr<IMFMediaBuffer> buffer;
  HRESULT hr = MFCreateMemoryBuffer(static_cast<DWORD>(size), &buffer);
  if (FAILED(hr)) return hr;
  ComPtr<IMFSample> created;
  hr = MFCreateSample(&created);
  if (FAILED(hr)) return hr;
  hr = created->AddBuffer(buffer.Get());
  if (FAILED(hr)) return hr;
  hr = FillSampleBuffer(created.Get(), buffer.Get(), data, size, time, duration,
                        native_nv12);
  if (FAILED(hr)) return hr;
  sample = std::move(created);
  return S_OK;
}

HRESULT ReadOutput(IMFTransform* transform, DWORD stream_id,
                   const MFT_OUTPUT_STREAM_INFO& info,
                   ComPtr<IMFSample>& sample,
                   ComPtr<IMFSample>& reusable_sample) {
  sample.Reset();
  ComPtr<IMFSample> supplied;
  const bool caller_supplies = !(info.dwFlags &
      (MFT_OUTPUT_STREAM_PROVIDES_SAMPLES |
       MFT_OUTPUT_STREAM_CAN_PROVIDE_SAMPLES));
  if (caller_supplies) {
    if (reusable_sample) {
      reusable_sample->AddRef();
      const ULONG refs = reusable_sample->Release();
      ComPtr<IMFMediaBuffer> existing_buf;
      DWORD max_len = 0;
      if (refs == 1 &&
          SUCCEEDED(reusable_sample->GetBufferByIndex(0, &existing_buf)) &&
          SUCCEEDED(existing_buf->GetMaxLength(&max_len)) &&
          max_len >= info.cbSize) {
        existing_buf->SetCurrentLength(0);
        supplied = reusable_sample;
      }
    }
    if (!supplied) {
      ComPtr<IMFMediaBuffer> buffer;
      HRESULT hr = MFCreateSample(&supplied);
      if (FAILED(hr)) return hr;
      hr = MFCreateAlignedMemoryBuffer(
          info.cbSize, info.cbAlignment ? info.cbAlignment - 1 : 0, &buffer);
      if (FAILED(hr)) return hr;
      hr = supplied->AddBuffer(buffer.Get());
      if (FAILED(hr)) return hr;
      reusable_sample = supplied;
    }
  }
  MFT_OUTPUT_DATA_BUFFER output{};
  output.dwStreamID = stream_id;
  output.pSample = supplied.Get();
  DWORD status = 0;
  const HRESULT hr = transform->ProcessOutput(0, 1, &output, &status);
  if (output.pEvents) output.pEvents->Release();
  if (output.pSample == supplied.Get())
    sample = supplied;
  else
    sample.Attach(output.pSample);
  return hr;
}

HRESULT ReadOutput(IMFTransform* transform, DWORD stream_id,
                   ComPtr<IMFSample>& sample) {
  sample.Reset();
  MFT_OUTPUT_STREAM_INFO info{};
  HRESULT hr = transform->GetOutputStreamInfo(stream_id, &info);
  if (FAILED(hr)) return hr;
  ComPtr<IMFSample> unused_reusable;
  return ReadOutput(transform, stream_id, info, sample, unused_reusable);
}

HRESULT ReadBytes(IMFSample* sample, std::vector<uint8_t>& bytes) {
  ComPtr<IMFMediaBuffer> buffer;
  HRESULT hr = sample->ConvertToContiguousBuffer(&buffer);
  if (FAILED(hr)) return hr;
  BYTE* data = nullptr;
  DWORD size = 0;
  hr = buffer->Lock(&data, nullptr, &size);
  if (FAILED(hr)) return hr;
  bytes.assign(data, data + size);
  buffer->Unlock();
  return S_OK;
}

void ShutdownTransform(ComPtr<IMFTransform>& transform) {
  if (!transform) return;
  transform->ProcessMessage(MFT_MESSAGE_COMMAND_FLUSH, 0);
  transform->ProcessMessage(MFT_MESSAGE_NOTIFY_END_OF_STREAM, 0);
  transform->ProcessMessage(MFT_MESSAGE_NOTIFY_END_STREAMING, 0);
  ComPtr<IMFShutdown> shutdown;
  if (SUCCEEDED(transform.As(&shutdown))) shutdown->Shutdown();
  transform.Reset();
}

std::vector<Nalu> AnnexBNalus(const uint8_t* data, size_t size, bool hevc) {
  std::vector<Nalu> result;
  if (!data) return result;
  size_t payload = size;
  auto append = [&](size_t end) {
    if (payload >= end) return true;
    if (hevc && (end - payload < 3 || (data[payload] & 0x80) ||
                 !(data[payload + 1] & 7)))
      return false;
    const auto type = hevc ? (data[payload] >> 1) & 63 : data[payload] & 31;
    result.push_back({payload, end - payload, static_cast<uint8_t>(type)});
    return true;
  };
  for (size_t i = 0; i + 2 < size;) {
    const void* hit = std::memchr(data + i, 0, size - 2 - i);
    if (!hit) break;
    i = static_cast<size_t>(static_cast<const uint8_t*>(hit) - data);
    size_t prefix = 0;
    if (data[i + 1] == 0) {
      if (data[i + 2] == 1)
        prefix = 3;
      else if (i + 3 < size && data[i + 2] == 0 && data[i + 3] == 1)
        prefix = 4;
    }
    if (!prefix) {
      ++i;
      continue;
    }
    if (!append(i)) return {};
    payload = i + prefix;
    i = payload;
  }
  if (!append(size)) return {};
  return result;
}
}  // namespace minirtc::wmf
