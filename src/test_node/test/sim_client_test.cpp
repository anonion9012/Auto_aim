#include "sim_client.hpp"
#include "sim_debug.hpp"

using namespace sim_standard3;

int main(int argc, char ** argv)
{
  try {
    if (argc != 2) throw std::runtime_error("Expected isolated test channel");
    LocalSimClient client(argv[1], .05, 1);
    const auto begin = Clock::now();
    while (!client.poll_state()) {
      if (Clock::now() - begin > 3s) throw std::runtime_error("No test state");
      std::this_thread::sleep_for(2ms);
    }
    bool locked = false;
    try { LocalSimClient duplicate(argv[1]); }
    catch (const std::exception &) { locked = true; }
    if (!locked) throw std::runtime_error("Client lock was not exclusive");
    const auto sent = client.send(true, .1, -.2, .3, -.4, .5, -.6, true);
    if (sent != client.read_json("command.json"))
      throw std::runtime_error("Reported command differs from IPC payload");
    client.request_frame();
    SimImage frame;
    while (!client.try_frame(frame)) {
      client.poll_state();
      std::this_thread::sleep_for(2ms);
    }
    if (frame.bgr.at<cv::Vec3b>(0, 0) != cv::Vec3b(211, 73, 11))
      throw std::runtime_error("RGB was not converted to owned BGR");
    {
      rm_sim::DebugClient debug(argv[1]);
      debug.submit_center(frame.metadata, {4, .125, .3});
      debug.submit_image(frame.metadata, frame.bgr(cv::Rect(1, 1, 3, 2)));
    }
    const auto pause_deadline = Clock::now() + 3s;
    while (!client.state().at("paused").get<bool>()) {
      if (Clock::now() > pause_deadline) throw std::runtime_error("No pause state");
      client.poll_state();
      std::this_thread::sleep_for(2ms);
    }
    const auto paused = client.send(true, .1, -.2, 0, 0, 0, 0, true);
    if (paused != client.read_json("command.json") || paused.at("control").get<bool>() || paused.at("fire").get<bool>())
      throw std::runtime_error("Reported pause command did not reflect control/fire gating");
    std::this_thread::sleep_for(80ms);
    if (client.fresh()) throw std::runtime_error("Repeated state stayed fresh");
    const auto stale = client.send(true, .1, -.2, 0, 0, 0, 0, true);
    if (stale != client.read_json("command.json") || stale.at("control").get<bool>() || stale.at("fire").get<bool>())
      throw std::runtime_error("Reported stale command did not reflect control/fire gating");
    std::cout << "PASS: lock, sequence, owned BGR, same-frame debug, pause and stale-state stop\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
