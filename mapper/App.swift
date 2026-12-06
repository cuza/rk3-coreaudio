// RK3 Mapper: edits the rk3-coreaudio MIDI mapping, replacing NI Controller Editor.
import SwiftUI
import CoreMIDI
import UniformTypeIdentifiers

// MARK: - Helper process (helper/main.c)

enum Helper {
    static let label = "dev.cuza.rk3.midihelper"
    static let calPort: UInt16 = 17892   // RK3_CTL_UDP_PORT in driver/rk3_ports.h
    static let calSeconds = 6.5          // helper captures for RK3_CAL_MS = 6000

    // SIGHUP makes the helper read midi.conf again.
    static func reload() -> Bool {
        run("/bin/launchctl", ["kill", "HUP", "gui/\(getuid())/\(label)"]) ||
            run("/usr/bin/pkill", ["-HUP", "-x", "rk3midihelper"])
    }

    static func startCalibration(_ p: Pedal) -> Bool {
        let fd = socket(AF_INET, SOCK_DGRAM, 0)
        guard fd >= 0 else { return false }
        defer { close(fd) }
        var a = sockaddr_in()
        a.sin_len = UInt8(MemoryLayout<sockaddr_in>.size)
        a.sin_family = sa_family_t(AF_INET)
        a.sin_port = calPort.bigEndian
        a.sin_addr.s_addr = inet_addr("127.0.0.1")
        let msg = Array("CAL \(p.axis)".utf8)
        let sent = withUnsafePointer(to: &a) {
            $0.withMemoryRebound(to: sockaddr.self, capacity: 1) {
                sendto(fd, msg, msg.count, 0, $0, socklen_t(MemoryLayout<sockaddr_in>.size))
            }
        }
        return sent == msg.count
    }

    private static func run(_ path: String, _ args: [String]) -> Bool {
        let p = Process()
        p.executableURL = URL(fileURLWithPath: path)
        p.arguments = args
        p.standardOutput = FileHandle.nullDevice
        p.standardError = FileHandle.nullDevice
        guard (try? p.run()) != nil else { return false }
        p.waitUntilExit()
        return p.terminationStatus == 0
    }
}

// MARK: - Live view of the "RigKontrol 3" CoreMIDI source

final class MIDIMonitor: ObservableObject {
    static let sourceName = "RigKontrol 3"
    @Published var values: [String: Int] = [:]   // MsgType.key -> last value
    @Published var connected = false
    @Published var pressed: Set<Int> = []        // switches held down now, from the helper's switch reports
    private var pressSource: DispatchSourceRead?
    private var client = MIDIClientRef()
    private var port = MIDIPortRef()
    private var sources: [MIDIEndpointRef] = []

    init() {
        MIDIClientCreateWithBlock("RK3 Mapper" as CFString, &client) { [weak self] _ in
            DispatchQueue.main.async { self?.connect() }
        }
        MIDIInputPortCreateWithProtocol(client, "in" as CFString, ._1_0, &port) { [weak self] list, _ in
            let msgs = Self.messages(list)
            if !msgs.isEmpty { DispatchQueue.main.async { self?.apply(msgs) } }
        }
        connect()
        listenForPresses()
    }

    // The helper forwards each switch report to RK3_UI_UDP_PORT (driver/rk3_ports.h):
    // a command byte, then one bit per switch.
    private func listenForPresses() {
        let fd = socket(AF_INET, SOCK_DGRAM, 0)
        var a = sockaddr_in()
        a.sin_len = UInt8(MemoryLayout<sockaddr_in>.size)
        a.sin_family = sa_family_t(AF_INET)
        a.sin_port = UInt16(17894).bigEndian
        a.sin_addr.s_addr = inet_addr("127.0.0.1")
        let bound = withUnsafePointer(to: &a) {
            $0.withMemoryRebound(to: sockaddr.self, capacity: 1) { bind(fd, $0, socklen_t(MemoryLayout<sockaddr_in>.size)) }
        }
        guard fd >= 0, bound == 0 else { close(fd); return }
        let src = DispatchSource.makeReadSource(fileDescriptor: fd, queue: .main)
        src.setEventHandler { [weak self] in
            var buf = [UInt8](repeating: 0, count: 64)
            let n = recv(fd, &buf, buf.count, 0)
            guard n >= 2, buf[0] == 0x4 else { return }
            // Switches 1 to 9 arrive as bits 4, 5, 6, 7, 0, 1, 2, 3, 8 (kLabelToBit in helper/rk3_midi.c).
            let bits = [4, 5, 6, 7, 0, 1, 2, 3, 8]
            self?.pressed = Set(bits.indices.filter { bits[$0] / 8 < n - 1 && buf[1 + bits[$0] / 8] >> (bits[$0] % 8) & 1 == 1 })
        }
        src.resume()
        pressSource = src
    }

    private func connect() {
        sources.forEach { MIDIPortDisconnectSource(port, $0) }
        sources = (0..<MIDIGetNumberOfSources()).map(MIDIGetSource).filter { src in
            var name: Unmanaged<CFString>?
            MIDIObjectGetStringProperty(src, kMIDIPropertyDisplayName, &name)
            return (name?.takeRetainedValue() as String?)?.contains(Self.sourceName) == true
        }
        sources.forEach { MIDIPortConnectSource(port, $0, nil) }
        connected = !sources.isEmpty
        if !connected { values = [:]; pressed = [] }   // no stale meter or LED for an unplugged pedal
    }

    private func apply(_ msgs: [(String, Int)]) {
        for (key, v) in msgs {
            values[key] = v
        }
    }

    // MIDI 1.0 channel and transport messages out of a UMP event list, as (MsgType.key, value).
    static func messages(_ list: UnsafePointer<MIDIEventList>) -> [(String, Int)] {
        let wordsPerType = [1, 1, 1, 2, 2, 4, 1, 1, 2, 2, 2, 3, 3, 4, 4, 4]
        var out: [(String, Int)] = []
        for pkt in list.unsafeSequence() {
            let n = Int(pkt.pointee.wordCount)
            withUnsafeBytes(of: pkt.pointee.words) { raw in
                let w = raw.bindMemory(to: UInt32.self)
                var i = 0
                while i < n {
                    let word = w[i]
                    let d1 = Int((word >> 8) & 0x7F), d2 = Int(word & 0x7F)
                    if word >> 28 == 0x2 {
                        switch (word >> 20) & 0xF {
                        case 0x8: out.append((MsgType.note.key(d1), 0))
                        case 0x9: out.append((MsgType.note.key(d1), d2))
                        case 0xA: out.append((MsgType.polyat.key(d1), d2))
                        case 0xB: out.append((MsgType.cc.key(d1), d2))
                        case 0xC: out.append((MsgType.program.key(0), d1))
                        case 0xD: out.append((MsgType.chanat.key(0), d1))
                        case 0xE: out.append((MsgType.pitchbend.key(0), d1 | d2 << 7))
                        default: break
                        }
                    } else if word >> 28 == 0x1 {
                        switch (word >> 16) & 0xFF {
                        case 0xF2: out.append((MsgType.songpos.key(0), d1 | d2 << 7))
                        case 0xFA: out.append((MsgType.start.key(0), 1))
                        case 0xFB: out.append((MsgType.continue.key(0), 1))
                        case 0xFC: out.append((MsgType.stop.key(0), 1))
                        default: break
                        }
                    }
                    i += wordsPerType[Int(word >> 28)]
                }
            }
        }
        return out
    }
}

extension MsgType {
    /// Key of this message in MIDIMonitor: the type, plus the number where there is one.
    func key(_ number: Int) -> String { hasNumber ? "\(rawValue)\(number)" : rawValue }
}

// MARK: - App state

enum Control: Hashable { case button(Int), pedal(Pedal) }

@MainActor
final class AppModel: ObservableObject {
    let midi = MIDIMonitor()
    @Published var config = RK3Config.load()
    @Published var saved = RK3Config.load()
    @Published var status = ""
    @Published var calibrating: Pedal?
    @Published var selected = Control.button(0)

    var dirty: Bool { config != saved }

    func save() {
        do {
            try config.save()
            config = RK3Config.load()   // show values clamped the same way the file has them
            saved = config
            status = Helper.reload() ? "Saved and applied" : "Saved. It applies when the pedal connects."
        } catch {
            status = "Save failed: \(error.localizedDescription)"
        }
    }

    func revert() {
        config = RK3Config.load()
        saved = config
        status = "Reverted to the saved mapping"
    }

    func resetDefaults() {
        config = RK3Config()
        status = "Defaults loaded. Save to apply them."
    }

    // Templates are mappings saved next to midi.conf. Opening one replaces the
    // controls and keeps this pedal's calibration, which belongs to the hardware.
    private func adopt(_ t: RK3Config, _ name: String) {
        var t = t
        for p in Pedal.allCases where t.jackSwitch[p] == nil && config.jackSwitch[p] == nil {
            t.pedals[p]!.calibMin = config.pedals[p]!.calibMin
            t.pedals[p]!.calibMax = config.pedals[p]!.calibMax
        }
        config = t
        status = "Loaded \(name). Save to apply it."
    }

    func openTemplate() {
        let panel = NSOpenPanel()
        try? FileManager.default.createDirectory(at: RK3Config.templatesURL, withIntermediateDirectories: true)
        panel.directoryURL = RK3Config.templatesURL
        panel.allowedContentTypes = [.init(filenameExtension: "conf")!]
        guard panel.runModal() == .OK, let url = panel.url else { return }
        adopt(RK3Config.load(from: url), url.deletingPathExtension().lastPathComponent)
    }

    func saveTemplate() {
        let panel = NSSavePanel()
        try? FileManager.default.createDirectory(at: RK3Config.templatesURL, withIntermediateDirectories: true)
        panel.directoryURL = RK3Config.templatesURL
        panel.nameFieldStringValue = "Template.conf"
        panel.allowedContentTypes = [.init(filenameExtension: "conf")!]
        guard panel.runModal() == .OK, let url = panel.url else { return }
        do {
            try config.save(to: url)
            status = "Template saved as \(url.lastPathComponent)"
        } catch {
            status = "Save failed: \(error.localizedDescription)"
        }
    }

    func loadNIDefaults() {
        config = RK3Config.niDefaults(base: config)
        status = "Controller Editor's factory mapping loaded. Save to apply it."
    }

    func importNI() {
        let panel = NSOpenPanel()
        panel.message = "Choose a Controller Editor template (.ncg) or configuration (.ncs)"
        panel.allowedContentTypes = ["ncg", "ncs"].map { .init(filenameExtension: $0)! }
        guard panel.runModal() == .OK, let url = panel.url else { return }
        guard let data = try? Data(contentsOf: url), let t = RK3Config.importNI(data, base: config) else {
            status = "\(url.lastPathComponent) is not a Rig Kontrol 3 template"
            return
        }
        adopt(t, url.lastPathComponent)
    }

    // The helper captures raw min/max for 6 s and writes them into midi.conf itself.
    // Only that pedal's calibration is merged back, so unsaved edits survive.
    func calibrate(_ p: Pedal) {
        guard midi.connected, Helper.startCalibration(p) else {
            status = "Plug in the pedal to calibrate"
            return
        }
        calibrating = p
        status = "Sweep the \(p.title.lowercased()) through its full travel a few times"
        Task {
            try? await Task.sleep(for: .seconds(Helper.calSeconds))
            calibrating = nil
            let disk = RK3Config.load().pedals[p]!
            let before = saved.pedals[p]!
            guard (disk.calibMin, disk.calibMax) != (before.calibMin, before.calibMax) else {
                status = "No change. Move the pedal through its full travel and try again."
                return
            }
            config.pedals[p]!.calibMin = disk.calibMin
            config.pedals[p]!.calibMax = disk.calibMax
            saved.pedals[p]!.calibMin = disk.calibMin
            saved.pedals[p]!.calibMax = disk.calibMax
            status = "\(p.title) calibrated: \(disk.calibMin) to \(disk.calibMax)"
        }
    }
}

// MARK: - App

final class AppDelegate: NSObject, NSApplicationDelegate {
    func applicationShouldTerminateAfterLastWindowClosed(_ sender: NSApplication) -> Bool { true }
}

@main
struct RK3MapperApp: App {
    @NSApplicationDelegateAdaptor(AppDelegate.self) private var delegate
    @StateObject private var model = AppModel()

    var body: some Scene {
        Window("RK3 Mapper", id: "main") {
            ContentView(model: model, midi: model.midi)
                .preferredColorScheme(.dark)
                .tint(Theme.accent)
        }
        .defaultSize(width: 1120, height: 620)
        .commands {
            CommandGroup(replacing: .saveItem) {
                Button("Save & Apply") { model.save() }
                    .keyboardShortcut("s")
                    .disabled(!model.dirty)
                Button("Revert to Saved") { model.revert() }
                    .disabled(!model.dirty)
                Divider()
                Button("Open Template…") { model.openTemplate() }
                    .keyboardShortcut("o")
                Button("Save as Template…") { model.saveTemplate() }
                    .keyboardShortcut("s", modifiers: [.command, .shift])
                Button("Import Controller Editor Template…") { model.importNI() }
                Button("Load Controller Editor Defaults") { model.loadNIDefaults() }
                Divider()
                Button("Reset to Defaults") { model.resetDefaults() }
            }
        }
    }
}

enum Theme {
    static let accent = Color(red: 1.0, green: 0.29, blue: 0.23)
    static let canvas = Color(white: 0.11)
    static let panel = Color(white: 0.115)
}

struct ContentView: View {
    @ObservedObject var model: AppModel
    @ObservedObject var midi: MIDIMonitor

    var body: some View {
        HStack(spacing: 0) {
            canvas
            Rectangle().fill(Color.black.opacity(0.6)).frame(width: 1)
            InspectorView(model: model, midi: midi).frame(width: 310)
        }
        .frame(minWidth: 960, minHeight: 520)
        .toolbar {
            ToolbarItem {
                Button { model.revert() } label: { Label("Revert", systemImage: "arrow.uturn.backward") }
                    .help("Discard changes and reload the saved mapping")
                    .disabled(!model.dirty)
            }
            ToolbarItem {
                Button("Save & Apply") { model.save() }
                    .buttonStyle(.borderedProminent)
                    .help("Write the mapping and apply it to the pedal now")
                    .disabled(!model.dirty)
            }
        }
    }

    private var canvas: some View {
        GeometryReader { g in
            let scale = min((g.size.width - 80) / DeviceView.size.width,
                            (g.size.height - 120) / DeviceView.size.height, 1.5)
            DeviceView(config: model.config, midi: midi, selected: $model.selected)
                .scaleEffect(max(scale, 0.5))
                .frame(width: g.size.width, height: g.size.height)
        }
        .background(Theme.canvas)
        .overlay(alignment: .bottom) { statusBar }
    }

    private var statusBar: some View {
        HStack(spacing: 8) {
            if !midi.connected {
                Circle().fill(Color.orange).frame(width: 8, height: 8)
                Text("Not connected. Plug in the pedal. If it stays this way, install the package again.")
            }
            Spacer()
            Text(model.status)
        }
        .font(.callout)
        .foregroundStyle(.secondary)
        .padding(.horizontal, 18).padding(.vertical, 12)
    }
}

// MARK: - Assign panel

struct InspectorView: View {
    @ObservedObject var model: AppModel
    @ObservedObject var midi: MIDIMonitor

    var body: some View {
        VStack(spacing: 0) {
            header
            Form {
                switch model.selected {
                case .button(let i): buttonSections($model.config.buttons[i])
                case .pedal(let p): pedalSections(p)
                }
                Section {
                    Picker("MIDI channel", selection: $model.config.channel) {
                        ForEach(1...16, id: \.self) { Text("\($0)").tag($0) }
                    }
                    Picker("Send to", selection: $model.config.output) {
                        ForEach(Output.allCases) { Text($0.title).tag($0) }
                    }
                    Picker("Display shows", selection: $model.config.display) {
                        ForEach(Display.allCases) { Text($0.title).tag($0) }
                    }
                } header: {
                    Text("All controls")
                } footer: {
                    Text("Controls send on this channel unless they have their own.")
                }
            }
            .formStyle(.grouped)
            .scrollContentBackground(.hidden)
        }
        .background(Theme.panel)
    }

    private var header: some View {
        let (title, subtitle): (String, String?) = {
            switch model.selected {
            case .button(let i): return i == 8 ? ("Toe switch", "Switch 9, under the treadle") : ("Switch \(i + 1)", nil)
            case .pedal(let p): return (p.title, nil)
            }
        }()
        return VStack(alignment: .leading, spacing: 2) {
            Text(title).font(.title3.weight(.semibold))
            if let subtitle { Text(subtitle).font(.caption).foregroundStyle(.secondary) }
        }
        .frame(maxWidth: .infinity, alignment: .leading)
        .padding(.horizontal, 20).padding(.top, 18).padding(.bottom, 6)
    }

    private func channelPicker(_ ch: Binding<Int?>) -> some View {
        Picker("Channel", selection: ch) {
            Text("Global (\(model.config.channel))").tag(Int?.none)
            ForEach(1...16, id: \.self) { Text("\($0)").tag(Int?.some($0)) }
        }
    }

    // Modes a type can use: Note toggles or gates, Pitchbend has no Inc, and
    // messages without a value can only be triggered.
    private static func modes(for t: MsgType) -> [ButtonMode] {
        switch t {
        case .start, .continue, .stop, .off: [.trigger]
        case .note: [.momentary, .toggle, .hold, .tap]
        case .pitchbend, .songpos: [.momentary, .toggle, .trigger]
        default: ButtonMode.allCases
        }
    }

    @ViewBuilder private func buttonSections(_ b: Binding<ButtonMap>, hasLED: Bool = true) -> some View {
        let v = b.wrappedValue
        let top = v.type.maxValue
        Section {
            Picker("Type", selection: b.type) {
                ForEach(MsgType.allCases) { Text($0.title).tag($0) }
            }
            if v.type.hasNumber {
                NumberField(title: v.type == .cc ? "CC number" : "Note", value: b.cc)
            }
            if v.type.hasChannel { channelPicker(b.channel) }
            if v.type.hasValue {
                Picker("Mode", selection: b.mode) {
                    ForEach(Self.modes(for: v.type)) { Text($0.title).tag($0) }
                }
            }
        } footer: {
            Text(v.type == .off ? "The switch sends nothing." : !v.type.hasValue ? "Sent once on each press." : Self.help[v.mode]!)
        }
        .onChange(of: v.type) { _, t in
            if !Self.modes(for: t).contains(b.wrappedValue.mode) { b.wrappedValue.mode = Self.modes(for: t)[0] }
            if b.wrappedValue.value > t.maxValue || t.maxValue != top { b.wrappedValue.value = t.maxValue }
            if b.wrappedValue.max > t.maxValue || t.maxValue != top { b.wrappedValue.max = t.maxValue }
        }
        if v.type.hasValue {
            Section("Values") {
                if v.mode == .inc {
                    NumberField(title: "From", value: b.min, range: 0...top)
                    NumberField(title: "To", value: b.max, range: 0...top)
                    NumberField(title: "Step", value: b.step, range: -127...127)
                    Toggle("Wrap around", isOn: b.wrap)
                } else {
                    NumberField(title: v.mode == .trigger ? "Value" : "On value", value: b.value, range: 0...top)
                    if v.mode != .trigger {
                        NumberField(title: "Off value", value: b.rest, range: 0...top)
                    }
                }
                if [.toggle, .trigger, .inc].contains(v.mode) {
                    Picker("Action on", selection: b.onUp) {
                        Text("Down").tag(false)
                        Text("Up").tag(true)
                    }
                }
            }
        }
        if v.mode == .hold || v.mode == .tap, v.type.hasNumber {
            Section("Long press") {
                LabeledContent(v.type == .cc ? "CC number" : "Note") {
                    TextField("", value: b.longCC, format: .number, prompt: Text("none"))
                        .labelsHidden().multilineTextAlignment(.trailing)
                        .textFieldStyle(.roundedBorder).frame(width: 64)
                }
                NumberField(title: "Hold time (ms)", value: b.timeMs, range: 1...10000, step: 50)
            }
        }
        if v.type != .off && hasLED {
            Section {
                Picker("LED on", selection: b.ledIn) {
                    Text("For MIDI out").tag(false)
                    Text("For MIDI in").tag(true)
                }
            } footer: {
                Text(v.ledIn
                     ? "The LED shows what your software last sent back for this control, so it follows changes made on screen."
                     : "The LED shows the switch's own state. Your software can still set a toggle by sending the same message back.")
            }
        }
    }

    private static let help: [ButtonMode: String] = [
        .momentary: "Sends the on value on press and the off value on release.",
        .toggle: "Each press flips between the on and off values.",
        .trigger: "Sends the value on each press. Nothing on release.",
        .inc: "Each press adds the step to the last value, within the range.",
        .hold: "Works like Gate, and also sends the long-press number when held past the hold time.",
        .tap: "A quick tap sends the number. Holding past the hold time sends the long-press number instead.",
    ]

    @ViewBuilder private func pedalSections(_ p: Pedal) -> some View {
        let m = Binding(get: { model.config.pedals[p]! }, set: { model.config.pedals[p] = $0 })
        let v = m.wrappedValue
        let top = v.type.maxValue
        let hasSwitch = Binding(get: { m.wrappedValue.switchCC != nil },
                                set: { m.wrappedValue.switchCC = $0 ? 64 : nil })
        let outMax = Binding(get: { m.wrappedValue.outMax ?? top },
                             set: { m.wrappedValue.outMax = $0 == top ? nil : $0 })
        let isSwitch = Binding(get: { model.config.jackSwitch[p] != nil },
                               set: { model.config.jackSwitch[p] = $0 ? ButtonMap(mode: .toggle, cc: 64) : nil })
        if p != .treadle {
            Section {
                Toggle("A footswitch is plugged in", isOn: isSwitch)
            } footer: {
                Text("Treats this jack as one more switch. Start with the footswitch released. The first reading counts as the released position.")
            }
        }
        if isSwitch.wrappedValue {
            buttonSections(Binding(get: { model.config.jackSwitch[p] ?? ButtonMap(cc: 64) },
                                   set: { model.config.jackSwitch[p] = $0 }), hasLED: false)
        } else {
            pedalBody(p, m, top: top, outMax: outMax, hasSwitch: hasSwitch)
        }
    }

    @ViewBuilder private func pedalBody(_ p: Pedal, _ m: Binding<PedalMap>, top: Int, outMax: Binding<Int>,
                                        hasSwitch: Binding<Bool>) -> some View {
        let v = m.wrappedValue
        Section {
            Picker("Type", selection: m.type) {
                ForEach(MsgType.pedalTypes) { Text($0.title).tag($0) }
            }
            if v.enabled {
                if v.type.hasNumber { NumberField(title: v.type == .cc ? "CC number" : "Note", value: m.cc) }
                channelPicker(m.channel)
                NumberField(title: "Heel value", value: m.outMin, range: 0...top)
                NumberField(title: "Toe value", value: outMax, range: 0...top)
                LabeledContent("Live") {
                    let live = midi.values[v.type.key(v.cc)] ?? 0
                    HStack(spacing: 8) {
                        // Drawn by hand: ProgressView eases to each new value and trails the pedal.
                        Capsule().fill(Color.white.opacity(0.12))
                            .overlay(alignment: .leading) {
                                Capsule().fill(Theme.accent).frame(width: 96 * Double(min(live, top)) / Double(top))
                            }
                            .frame(width: 96, height: 5)
                        Text("\(live)").monospacedDigit().foregroundStyle(.secondary).frame(width: 44, alignment: .trailing)
                    }
                }
            }
        } footer: {
            if v.enabled { Text("A heel value above the toe value inverts the pedal.") }
        }
        .onChange(of: v.type) { _, t in
            m.wrappedValue.outMax = nil
            if m.wrappedValue.outMin > t.maxValue { m.wrappedValue.outMin = 0 }
        }
        Section {
            NumberField(title: "Minimum", value: m.calibMin, range: 0...65535)
            NumberField(title: "Maximum", value: m.calibMax, range: 0...65535)
            NumberField(title: "Dead zone (%)", value: m.dead, range: 0...40)
            Button {
                model.calibrate(p)
            } label: {
                Text(model.calibrating == p ? "Sweep the pedal now" : "Calibrate")
                    .frame(maxWidth: .infinity)
            }
            .disabled(model.calibrating != nil)
        } header: {
            Text("Calibration")
        } footer: {
            Text("Raw sensor readings at the two ends of the pedal's travel. Calibrate measures them for 6 seconds. The dead zone is the part of the travel at each end that already counts as the end.")
        }
        Section {
            Toggle("Send an on/off CC too", isOn: hasSwitch)
            if hasSwitch.wrappedValue {
                NumberField(title: "CC number", value: Binding(get: { m.wrappedValue.switchCC ?? 64 },
                                                               set: { m.wrappedValue.switchCC = $0 }))
                NumberField(title: "Turns on at", value: m.son)
                NumberField(title: "Turns off below", value: m.soff)
            }
        } header: {
            Text("On/off switch")
        }
    }
}

struct NumberField: View {
    let title: String
    @Binding var value: Int
    var range = 0...127
    var step = 1

    var body: some View {
        LabeledContent(title) {
            HStack(spacing: 4) {
                TextField("", value: $value, format: .number.grouping(.never))
                    .labelsHidden().multilineTextAlignment(.trailing)
                    .textFieldStyle(.roundedBorder).frame(width: 64)
                Stepper("", value: $value, in: range, step: step).labelsHidden()
            }
        }
        .onChange(of: value) { _, v in
            let c = min(max(v, range.lowerBound), range.upperBound)
            if c != v { value = c }
        }
    }
}

extension PedalMap {
    var chipText: String { enabled ? type.chip(cc) : (switchCC.map { "SW \($0)" } ?? "Off") }
}

// MARK: - Device drawing (laid out like NI Controller Editor's RK3 view)

struct DeviceView: View {
    static let size = CGSize(width: 638, height: 334)
    static let cell = CGSize(width: 104, height: 116)
    // As printed on the hardware: the top row doubles as Guitar Rig shortcuts.
    static let labels = ["1", "2", "3", "4", "5 / PREV", "6 / NEXT", "7 / TUNER", "8 / TAP", "9"]

    let config: RK3Config
    @ObservedObject var midi: MIDIMonitor
    @Binding var selected: Control

    var body: some View {
        VStack(alignment: .leading, spacing: 0) {
            jackRow { _ in   // the two jack sockets, seen from above
                Rectangle().fill(Color(white: 0.2)).frame(width: 34, height: 7)
            }
            .padding(.leading, 14)
            // The treadle runs the body's full depth and overhangs it a little,
            // as on the hardware. The jack strip only spans the switches.
            HStack(spacing: 10) {
                VStack(alignment: .leading, spacing: 10) {
                    VStack(spacing: 4) {
                        jackLabel
                        jackRow { jack($0) }
                    }
                    HStack(spacing: 8) {
                        ForEach(4..<8, id: \.self) { switchCell($0) }
                    }
                    HStack(spacing: 8) {
                        ForEach(0..<4, id: \.self) { switchCell($0) }
                    }
                }
                treadle.padding(.vertical, -8)
            }
            .padding(14)
            .background(chassis(radius: 14))
        }
        .frame(width: Self.size.width, height: Self.size.height)
        .shadow(color: .black.opacity(0.55), radius: 24, y: 14)
        .animation(.easeOut(duration: 0.12), value: selected)
    }

    private func chassis(radius: CGFloat, topOnly: Bool = false) -> some View {
        let shape = UnevenRoundedRectangle(topLeadingRadius: radius, bottomLeadingRadius: topOnly ? 0 : radius,
                                           bottomTrailingRadius: topOnly ? 0 : radius, topTrailingRadius: radius,
                                           style: .continuous)
        return shape
            .fill(LinearGradient(colors: [Color(white: 0.27), Color(white: 0.18)], startPoint: .top, endPoint: .bottom))
            .overlay(shape.stroke(LinearGradient(colors: [Color.white.opacity(0.22), Color.black.opacity(0.5)],
                                                 startPoint: .top, endPoint: .bottom), lineWidth: 1))
    }

    // The two rear pedal jacks sit above switches 6 and 7, jack 2 on the left.
    private func jackRow<V: View>(@ViewBuilder _ item: @escaping (Pedal) -> V) -> some View {
        HStack(spacing: 8) {
            ForEach([Pedal.exp2, .exp1], id: \.self) { item($0).frame(width: Self.cell.width) }
        }
        .padding(.leading, Self.cell.width + 8)
    }

    // Printed on the hardware as one label between the two jacks: 2, a rule, PEDAL, a rule, 1.
    private var jackLabel: some View {
        let rule = Rectangle().fill(Color.white.opacity(0.35)).frame(height: 1)
        return HStack(spacing: 6) {
            Text("2"); rule; Text("PEDAL"); rule; Text("1")
        }
        .font(.system(size: 10, weight: .semibold))
        .foregroundStyle(.white.opacity(0.55))
        .padding(.horizontal, (Self.cell.width - 76) / 2)   // as wide as the two chips
        .frame(width: Self.cell.width * 2 + 8)
        .padding(.leading, Self.cell.width + 8)
    }

    private func jack(_ p: Pedal) -> some View {
        let text = config.jackSwitch[p].map { $0.type.chip($0.cc) } ?? config.pedals[p]!.chipText
        return Chip(text: text, selected: selected == .pedal(p), dimmed: text == "Off")
            .contentShape(Rectangle())
            .onTapGesture { selected = .pedal(p) }
    }

    private func switchCell(_ i: Int) -> some View {
        let b = config.buttons[i]
        let lit = isLit(i)
        return Well(selected: selected == .button(i)) {
            VStack(spacing: 8) {
                HStack {
                    Text(Self.labels[i]).font(.system(size: 11, weight: .bold, design: .rounded))
                        .foregroundStyle(.white.opacity(0.5))
                    Spacer()
                    LED(lit: lit)
                }
                .padding(.horizontal, 11)
                FootSwitch(pressed: midi.pressed.contains(i))
                Chip(text: b.type.chip(b.cc), selected: selected == .button(i), dimmed: b.type == .off)
            }
        }
        .onTapGesture { selected = .button(i) }
    }

    // Switch 9 is the toe switch under the treadle, so it is drawn on the pedal.
    private var treadle: some View {
        let b = config.buttons[8]
        return TreadleView(
            tilt: tilt,
            chip: config.pedals[.treadle]!.chipText,
            selected: selected == .pedal(.treadle),
            toeChip: b.type.chip(b.cc),
            toeOff: b.type == .off,
            toeLit: isLit(8),
            toePressed: midi.pressed.contains(8),
            toeSelected: selected == .button(8),
            onPedal: { selected = .pedal(.treadle) },
            onToe: { selected = .button(8) })
    }

    // The same rule as the hardware LED (btn_led in helper/rk3_midi.c): a toggle
    // shows its latch, inc shows "above its minimum", and the rest show the switch
    // being held. With "LED for MIDI in" the pedal follows what the software sends
    // back, which this app cannot see, so the control's own last value stands in.
    private func isLit(_ i: Int) -> Bool {
        let b = config.buttons[i]
        guard b.type != .off else { return false }
        let v = midi.values[b.type.key(b.cc)]
        switch b.mode {
        case .toggle: return (v ?? 0) > min(b.rest, b.value)
        case .inc: return !b.ledIn && (v ?? 0) > b.min
        default: return b.ledIn ? (v ?? 0) > min(b.rest, b.value) : midi.pressed.contains(i)
        }
    }

    // Flat with the toe fully down, and before the treadle has sent a value.
    // The toe end rises up to 20 degrees as the pedal comes back to the heel.
    private var tilt: Double {
        let m = config.pedals[.treadle]!
        guard m.enabled, midi.values[m.type.key(m.cc)] != nil else { return 0 }
        return (level(.treadle) - 1) * 20
    }

    private func level(_ p: Pedal) -> Double {
        let m = config.pedals[p]!
        guard m.enabled, let v = midi.values[m.type.key(m.cc)] else { return 0 }
        let lo = Double(m.outMin), hi = Double(m.outMax ?? m.type.maxValue)
        return hi == lo ? 0 : min(max((Double(v) - lo) / (hi - lo), 0), 1)
    }
}

struct Well<Content: View>: View {
    let selected: Bool
    @ViewBuilder var content: Content
    @State private var hover = false

    var body: some View {
        let shape = RoundedRectangle(cornerRadius: 9, style: .continuous)
        content
            .padding(.vertical, 10)
            .frame(width: DeviceView.cell.width, height: DeviceView.cell.height)
            .background(shape.fill(Color.black.opacity(hover || selected ? 0.2 : 0.32)))
            .overlay(shape.stroke(LinearGradient(colors: [Color.black.opacity(0.6), Color.white.opacity(0.1)],
                                                 startPoint: .top, endPoint: .bottom), lineWidth: 1))
            .overlay(shape.stroke(Theme.accent.opacity(selected ? 0.9 : 0), lineWidth: 1.5))
            .contentShape(shape)
            .onHover { hover = $0 }
    }
}

struct LED: View {
    let lit: Bool
    var body: some View {
        Circle()
            .fill(lit ? Theme.accent : Color(red: 0.3, green: 0.07, blue: 0.06))
            .frame(width: 7, height: 7)
            .overlay(Circle().stroke(Color.black.opacity(0.5), lineWidth: 0.5))
            .shadow(color: lit ? Theme.accent : .clear, radius: 5)
    }
}

struct FootSwitch: View {
    let pressed: Bool
    var body: some View {
        ZStack {
            Circle()
                .fill(LinearGradient(colors: [Color(white: 0.06), Color(white: 0.34)], startPoint: .top, endPoint: .bottom))
                .frame(width: 40, height: 40)
            Group {   // the cap sinks and darkens while the switch is down
                Circle()
                    .fill(LinearGradient(colors: [Color(white: 0.98), Color(white: 0.4)],
                                         startPoint: .topLeading, endPoint: .bottomTrailing))
                    .frame(width: 31, height: 31)
                Circle()
                    .fill(RadialGradient(colors: [Color(white: 0.86), Color(white: 0.58)],
                                         center: UnitPoint(x: 0.4, y: 0.35), startRadius: 0, endRadius: 14))
                    .frame(width: 23, height: 23)
            }
            .scaleEffect(pressed ? 0.8 : 1)
            .brightness(pressed ? -0.25 : 0)
        }
        .shadow(color: .black.opacity(0.55), radius: pressed ? 1 : 3, y: pressed ? 1 : 2)
        .animation(.easeOut(duration: 0.07), value: pressed)
    }
}

struct Chip: View {
    let text: String
    let selected: Bool
    var dimmed = false
    var body: some View {
        let shape = RoundedRectangle(cornerRadius: 4, style: .continuous)
        Text(text)
            .font(.system(size: 12, weight: .semibold).monospacedDigit())
            .foregroundStyle(Color(white: 0.1))
            .frame(width: 76, height: 22)
            .background(shape.fill(LinearGradient(colors: [Color(white: 0.96), Color(white: 0.8)],
                                                  startPoint: .top, endPoint: .bottom)))
            .opacity(dimmed ? 0.45 : 1)
            .overlay(shape.stroke(selected ? Theme.accent : Color.black.opacity(0.4), lineWidth: selected ? 2 : 1))
    }
}

struct TreadleView: View {
    let tilt: Double
    let chip: String
    let selected: Bool
    let toeChip: String
    let toeOff: Bool
    let toeLit: Bool
    let toePressed: Bool
    let toeSelected: Bool
    let onPedal: () -> Void
    let onToe: () -> Void
    @State private var hover = false

    var body: some View {
        let shape = RoundedRectangle(cornerRadius: 10, style: .continuous)
        VStack(spacing: 8) {
            toe.hidden()   // keeps the room for the toe switch drawn on top
            VStack(spacing: 6) {   // rubber tread, then the pedal's assignment
                ForEach(0..<11, id: \.self) { _ in
                    Capsule().fill(LinearGradient(colors: [Color.black.opacity(0.75), Color(white: 0.2)],
                                                  startPoint: .top, endPoint: .bottom))
                }
                Chip(text: chip, selected: selected, dimmed: chip == "Off").padding(.top, 4)
            }
        }
        .padding(10)
        .frame(width: 132)
        .background(shape.fill(LinearGradient(colors: [Color(white: hover ? 0.16 : 0.13), Color(white: 0.07)],
                                              startPoint: .top, endPoint: .bottom)))
        .overlay(shape.stroke(selected ? Theme.accent : Color.white.opacity(0.14), lineWidth: selected ? 2 : 1))
        .contentShape(shape)
        .onHover { hover = $0 }
        .onTapGesture(perform: onPedal)
        // The plate rocks with the pedal: its toe end, at the top, lifts toward the
        // viewer as the pedal comes up. No easing, so it does not trail the foot.
        // The hinge sits 30% up from the heel.
        .rotation3DEffect(.degrees(tilt), axis: (x: 1, y: 0, z: 0), anchor: UnitPoint(x: 0.5, y: 0.7), perspective: 0.6)
        // The toe switch is on the body under the plate, so it stays still.
        .overlay(alignment: .topLeading) { toe.frame(width: 132 - 20).padding(10) }
    }

    // The toe switch at the top of the pedal. Its tap wins over the pedal's.
    private var toe: some View {
        let shape = RoundedRectangle(cornerRadius: 7, style: .continuous)
        return VStack(spacing: 6) {
            HStack {
                Text("TOE SWITCH").font(.system(size: 9, weight: .bold)).foregroundStyle(.white.opacity(0.5))
                Spacer()
                LED(lit: toeLit)
            }
            FootSwitch(pressed: toePressed).scaleEffect(0.8).frame(height: 32)
            Chip(text: toeChip, selected: toeSelected, dimmed: toeOff)
        }
        .padding(.horizontal, 6).padding(.vertical, 8)
        .background(shape.fill(Color.black.opacity(toeSelected ? 0.25 : 0.4)))
        .overlay(shape.stroke(toeSelected ? Theme.accent.opacity(0.9) : Color.white.opacity(0.12),
                              lineWidth: toeSelected ? 1.5 : 1))
        .contentShape(shape)
        .onTapGesture(perform: onToe)
    }
}
