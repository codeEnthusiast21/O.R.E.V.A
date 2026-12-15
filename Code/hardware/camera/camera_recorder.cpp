#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <poll.h>

#include <atomic>
#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;

static std::atomic<bool> running{true};

void handle_signal(int) {
    running = false;
}

void check_ioctl(int fd, unsigned long request, void* arg,
                 const std::string& operation) {
    if (ioctl(fd, request, arg) == -1) {
        throw std::runtime_error(operation + ": " + strerror(errno));
    }
}

struct Buffer {
    void* start = nullptr;
    size_t length = 0;
};

int main(int argc, char* argv[]) {
    if (argc < 2 || argc > 3) {
        std::cerr << "Usage: " << argv[0]
                  << " OUTPUT_DIRECTORY [FRAME_COUNT]\n";
        return 1;
    }

    const std::string output_dir = argv[1];
    const long frame_limit = (argc == 3) ? std::stol(argv[2]) : 0;

    if (frame_limit < 0) {
        std::cerr << "Frame count cannot be negative.\n";
        return 1;
    }

    int fd = -1;
    bool streaming = false;
    std::vector<Buffer> buffers;

    try {
        fs::create_directories(output_dir);

        std::ofstream manifest(output_dir + "/manifest.csv");
        if (!manifest) {
            throw std::runtime_error("Cannot create manifest.csv");
        }

        manifest << "sequence,filename,monotonic_timestamp_ns,"
                    "timestamp_seconds,timestamp_microseconds,"
                    "timestamp_clock,timestamp_source,buffer_flags,bytes_used\n";
        manifest.flush();

        fd = open("/dev/video0", O_RDWR | O_NONBLOCK);
        if (fd < 0) {
            throw std::runtime_error("Cannot open /dev/video0: " +
                                     std::string(strerror(errno)));
        }

        v4l2_capability capability{};
        check_ioctl(fd, VIDIOC_QUERYCAP, &capability, "VIDIOC_QUERYCAP");

        uint32_t caps = capability.capabilities;
        if (caps & V4L2_CAP_DEVICE_CAPS) {
            caps = capability.device_caps;
        }

        if (!(caps & V4L2_CAP_VIDEO_CAPTURE) ||
            !(caps & V4L2_CAP_STREAMING)) {
            throw std::runtime_error(
                "Camera does not support video capture with streaming I/O");
        }

        v4l2_format format{};
        format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        format.fmt.pix.width = 2592;
        format.fmt.pix.height = 1944;
        format.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
        format.fmt.pix.field = V4L2_FIELD_NONE;

        check_ioctl(fd, VIDIOC_S_FMT, &format, "VIDIOC_S_FMT");

        if (format.fmt.pix.width != 2592 ||
            format.fmt.pix.height != 1944 ||
            format.fmt.pix.pixelformat != V4L2_PIX_FMT_MJPEG) {
            throw std::runtime_error("Camera did not accept requested format");
        }

        v4l2_streamparm parameters{};
        parameters.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        parameters.parm.capture.timeperframe.numerator = 1;
        parameters.parm.capture.timeperframe.denominator = 30;
        check_ioctl(fd, VIDIOC_S_PARM, &parameters, "VIDIOC_S_PARM");

        v4l2_requestbuffers request{};
        request.count = 4;
        request.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        request.memory = V4L2_MEMORY_MMAP;
        check_ioctl(fd, VIDIOC_REQBUFS, &request, "VIDIOC_REQBUFS");

        if (request.count < 2) {
            throw std::runtime_error("Insufficient V4L2 buffers allocated");
        }

        buffers.resize(request.count);

        for (unsigned int i = 0; i < request.count; ++i) {
            v4l2_buffer buffer{};
            buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buffer.memory = V4L2_MEMORY_MMAP;
            buffer.index = i;

            check_ioctl(fd, VIDIOC_QUERYBUF, &buffer, "VIDIOC_QUERYBUF");

            buffers[i].length = buffer.length;
            buffers[i].start = mmap(nullptr, buffer.length,
                                    PROT_READ | PROT_WRITE, MAP_SHARED,
                                    fd, buffer.m.offset);

            if (buffers[i].start == MAP_FAILED) {
                buffers[i].start = nullptr;
                throw std::runtime_error("mmap failed: " +
                                         std::string(strerror(errno)));
            }

            check_ioctl(fd, VIDIOC_QBUF, &buffer, "VIDIOC_QBUF");
        }

        v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        check_ioctl(fd, VIDIOC_STREAMON, &type, "VIDIOC_STREAMON");
        streaming = true;

        std::cout << "Camera recording started\n"
                  << "Resolution: 2592x1944 MJPEG @ 30 FPS\n"
                  << "Output: " << output_dir << "\n"
                  << "Frame limit: "
                  << (frame_limit == 0 ? "unlimited" :
                      std::to_string(frame_limit)) << "\n";

        signal(SIGINT, handle_signal);
        signal(SIGTERM, handle_signal);

        long saved = 0;

        while (running && (frame_limit == 0 || saved < frame_limit)) {
            pollfd pfd{};
            pfd.fd = fd;
            pfd.events = POLLIN;

            int ready = poll(&pfd, 1, 2000);

            if (ready < 0) {
                if (errno == EINTR) continue;
                throw std::runtime_error("poll failed: " +
                                         std::string(strerror(errno)));
            }

            if (ready == 0) {
                throw std::runtime_error("Camera frame timeout");
            }

            v4l2_buffer buffer{};
            buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buffer.memory = V4L2_MEMORY_MMAP;

            if (ioctl(fd, VIDIOC_DQBUF, &buffer) == -1) {
                if (errno == EAGAIN || errno == EINTR) continue;
                throw std::runtime_error("VIDIOC_DQBUF failed: " +
                                         std::string(strerror(errno)));
            }

            if (buffer.index >= buffers.size() ||
                buffer.bytesused > buffers[buffer.index].length) {
                throw std::runtime_error("Invalid V4L2 buffer metadata");
            }

            const auto* data =
                static_cast<const unsigned char*>(buffers[buffer.index].start);

            if (buffer.bytesused < 4 ||
                data[0] != 0xFF || data[1] != 0xD8 ||
                data[buffer.bytesused - 2] != 0xFF ||
                data[buffer.bytesused - 1] != 0xD9) {
                throw std::runtime_error("Invalid JPEG frame received");
            }

            const uint64_t timestamp_ns =
                static_cast<uint64_t>(buffer.timestamp.tv_sec) *
                    1000000000ULL +
                static_cast<uint64_t>(buffer.timestamp.tv_usec) * 1000ULL;

            std::ostringstream filename;
            filename << "frame_" << std::setw(6) << std::setfill('0')
                     << (saved + 1) << ".jpg";

            std::ofstream image_file(
                output_dir + "/" + filename.str(),
                std::ios::binary);

            image_file.write(reinterpret_cast<const char*>(data),
                             buffer.bytesused);
            image_file.close();

            if (!image_file) {
                throw std::runtime_error("Failed to write JPEG file");
            }

            const uint32_t clock_type =
                buffer.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK;
            const uint32_t source =
                buffer.flags & V4L2_BUF_FLAG_TSTAMP_SRC_MASK;

            std::string clock_name = "unknown";
            if (clock_type == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC)
                clock_name = "monotonic";
            else if (clock_type == V4L2_BUF_FLAG_TIMESTAMP_COPY)
                clock_name = "copy";
            else if (clock_type == V4L2_BUF_FLAG_TIMESTAMP_UNKNOWN)
                clock_name = "unknown";

            std::string source_name = "unknown";
            if (source == V4L2_BUF_FLAG_TSTAMP_SRC_SOE)
                source_name = "SOE";
            else if (source == V4L2_BUF_FLAG_TSTAMP_SRC_EOF)
                source_name = "EOF";

            manifest << buffer.sequence << ","
                     << filename.str() << ","
                     << timestamp_ns << ","
                     << buffer.timestamp.tv_sec << ","
                     << buffer.timestamp.tv_usec << ","
                     << clock_name << ","
                     << source_name << ","
                     << buffer.flags << ","
                     << buffer.bytesused << "\n";

            manifest.flush();

            ++saved;

            if (saved % 30 == 0 || saved == 1) {
                std::cout << "Frames saved: " << saved << "\n";
            }

            check_ioctl(fd, VIDIOC_QBUF, &buffer, "VIDIOC_QBUF");
        }

        if (streaming) {
            check_ioctl(fd, VIDIOC_STREAMOFF, &type, "VIDIOC_STREAMOFF");
            streaming = false;
        }

        std::cout << "Recording finished. Frames saved: " << saved << "\n";

    } catch (const std::exception& error) {
        std::cerr << "\nERROR: " << error.what() << "\n";
        running = false;
    }

    if (streaming && fd >= 0) {
        v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        ioctl(fd, VIDIOC_STREAMOFF, &type);
    }

    for (auto& buffer : buffers) {
        if (buffer.start && buffer.length) {
            munmap(buffer.start, buffer.length);
        }
    }

    if (fd >= 0) close(fd);

    return running ? 0 : 0;
}
