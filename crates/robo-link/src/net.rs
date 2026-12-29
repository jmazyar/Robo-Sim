//! This computer's network adapters, the parts of a robot's address, and
//! quick, light ways to see whether a robot answers, before connecting.

use crate::ur::{RTDE_PORT, SCRIPT_PORT};
use anyhow::anyhow;
use robo_msgs::Connection;
use std::io::{BufRead, BufReader, ErrorKind, Read};
use std::net::{IpAddr, Ipv4Addr, SocketAddr, TcpStream, ToSocketAddrs, UdpSocket};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Duration, Instant};
use zenoh::Wait;
use zenoh::config::WhatAmI;

/// Whether `adapters` can list them here.
pub const LISTS_ADAPTERS: bool = cfg!(any(unix, windows));

/// The dashboard server of Universal Robots' controllers, which says what
/// it is.
pub const UR_DASHBOARD: u16 = 29999;

/// The ports of Universal Robots' controllers that the app uses.
pub const UR_PORTS: [u16; 2] = [RTDE_PORT, SCRIPT_PORT];

/// How many robots a search knocks on at once.
const KNOCKERS: usize = 32;

/// A network adapter of this computer that is up, with its IPv4 addresses.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Adapter {
    /// The system's name, such as eth0 or wlan0.
    pub name: String,
    /// What to show, such as "Wi-Fi (wlan0) 192.168.1.5/24".
    pub label: String,
    /// Each address with its prefix length, such as 24 for 255.255.255.0.
    pub ips: Vec<(Ipv4Addr, u8)>,
}

impl Adapter {
    pub fn new(name: String, ips: Vec<(Ipv4Addr, u8)>) -> Self {
        let kind = kind(&name);
        // Windows' names, such as "Wi-Fi 2", say it already.
        let mut label = if name.to_lowercase().starts_with(&kind.to_lowercase()) {
            name.clone()
        } else {
            format!("{kind} ({name})")
        };
        if let Some((ip, prefix)) = ips.first() {
            label += &format!(" {ip}/{prefix}");
        }
        if ips.len() > 1 {
            label += &format!(" +{}", ips.len() - 1);
        }
        Self { name, label, ips }
    }

    /// This computer's address on this adapter in the network of `robot`,
    /// if it has one there.
    pub fn address_near(&self, robot: Ipv4Addr) -> Option<Ipv4Addr> {
        let near = (self.ips.iter()).find(|(ip, prefix)| same_subnet(*ip, robot, *prefix));
        near.map(|(ip, _)| *ip)
    }

    /// The address to send from towards `robot`: the one in its network, or
    /// else the first.
    pub fn address_for(&self, robot: Option<Ipv4Addr>) -> Option<Ipv4Addr> {
        let near = robot.and_then(|r| self.address_near(r));
        near.or(self.ips.first().map(|(ip, _)| *ip))
    }
}

/// What kind of adapter a name usually means, in words.
fn kind(name: &str) -> &'static str {
    let name = name.to_lowercase();
    let starts = |prefixes: &[&str]| prefixes.iter().any(|p| name.starts_with(p));
    if starts(&["wl", "wifi", "wi-fi", "ath"]) {
        "Wi-Fi"
    } else if starts(&["usb", "enx", "rndis"]) {
        "USB"
    } else if starts(&["eth", "enp", "eno", "ens"]) {
        "Ethernet"
    } else if starts(&["docker", "br-", "veth", "virbr", "vmnet", "lxc"]) {
        "Virtual"
    } else if starts(&["tun", "tap", "wg", "tailscale", "utun", "ppp", "zt"]) {
        "VPN"
    } else {
        "Network"
    }
}

/// This computer's adapters that are up, with IPv4 addresses, but not the
/// loopback. Empty where `LISTS_ADAPTERS` is false.
#[cfg(unix)]
pub fn adapters() -> Vec<Adapter> {
    let mut adapters = Vec::new();
    for i in pnet_datalink::interfaces() {
        if !i.is_up() || i.is_loopback() {
            continue;
        }
        let ips: Vec<(Ipv4Addr, u8)> = (i.ips.iter())
            .filter_map(|n| match n.ip() {
                IpAddr::V4(ip) => Some((ip, n.prefix())),
                IpAddr::V6(_) => None,
            })
            .collect();
        if !ips.is_empty() {
            adapters.push(Adapter::new(i.name, ips));
        }
    }
    adapters
}

/// This computer's adapters that are up, with IPv4 addresses, but not the
/// loopback, by the names that Windows shows, such as "Wi-Fi".
#[cfg(windows)]
pub fn adapters() -> Vec<Adapter> {
    use windows_sys::Win32::Foundation::ERROR_BUFFER_OVERFLOW;
    use windows_sys::Win32::NetworkManagement::IpHelper::{
        GAA_FLAG_SKIP_ANYCAST, GAA_FLAG_SKIP_DNS_SERVER, GAA_FLAG_SKIP_MULTICAST,
        GetAdaptersAddresses, IF_TYPE_SOFTWARE_LOOPBACK, IP_ADAPTER_ADDRESSES_LH,
    };
    use windows_sys::Win32::NetworkManagement::Ndis::IfOperStatusUp;
    use windows_sys::Win32::Networking::WinSock::{AF_INET, SOCKADDR_IN};

    let flags = GAA_FLAG_SKIP_ANYCAST | GAA_FLAG_SKIP_MULTICAST | GAA_FLAG_SKIP_DNS_SERVER;
    // In u64s, so that the list in it is aligned. Windows says how many bytes
    // it needs when they are too few.
    let (family, none) = (u32::from(AF_INET), std::ptr::null());
    let mut size: u32 = 16 * 1024;
    let mut filled = None;
    for _ in 0..3 {
        let mut buffer = vec![0u64; (size as usize).div_ceil(8)];
        let first = buffer.as_mut_ptr().cast::<IP_ADAPTER_ADDRESSES_LH>();
        // SAFETY: the buffer has room for `size` bytes, aligned for the list.
        let error = unsafe { GetAdaptersAddresses(family, flags, none, first, &mut size) };
        if error == 0 {
            filled = Some(buffer);
            break;
        }
        if error != ERROR_BUFFER_OVERFLOW {
            break;
        }
    }
    let Some(buffer) = filled else {
        return Vec::new();
    };
    let mut adapters = Vec::new();
    let mut next = buffer.as_ptr().cast::<IP_ADAPTER_ADDRESSES_LH>();
    // SAFETY: Windows filled the buffer with a list of adapters, each with a
    // list of its addresses, which point into the buffer only.
    unsafe {
        while let Some(a) = next.as_ref() {
            next = a.Next.cast_const();
            if a.OperStatus != IfOperStatusUp || a.IfType == IF_TYPE_SOFTWARE_LOOPBACK {
                continue;
            }
            let mut ips = Vec::new();
            let mut address = a.FirstUnicastAddress.cast_const();
            while let Some(u) = address.as_ref() {
                address = u.Next.cast_const();
                let at = u.Address.lpSockaddr;
                if at.is_null() || (*at).sa_family != AF_INET {
                    continue;
                }
                let v4 = &*at.cast::<SOCKADDR_IN>();
                let ip = Ipv4Addr::from(u32::from_be(v4.sin_addr.S_un.S_addr));
                ips.push((ip, u.OnLinkPrefixLength));
            }
            if !ips.is_empty() {
                adapters.push(Adapter::new(wide(a.FriendlyName), ips));
            }
        }
    }
    adapters
}

/// A name that Windows ends with a zero.
#[cfg(windows)]
fn wide(text: *const u16) -> String {
    if text.is_null() {
        return String::new();
    }
    // SAFETY: Windows ends the text with a zero, and it is that long.
    unsafe {
        let len = (0..).take_while(|&i| *text.add(i) != 0).count();
        String::from_utf16_lossy(std::slice::from_raw_parts(text, len))
    }
}

/// This computer's adapters: none listed here.
#[cfg(not(any(unix, windows)))]
pub fn adapters() -> Vec<Adapter> {
    Vec::new()
}

/// Whether `a` and `b` are in the same network of `prefix` bits.
pub fn same_subnet(a: Ipv4Addr, b: Ipv4Addr, prefix: u8) -> bool {
    let bits = 32 - u32::from(prefix.min(32));
    let mask = u32::MAX.checked_shl(bits).unwrap_or(0);
    u32::from(a) & mask == u32::from(b) & mask
}

/// The address that this computer sends from to reach `to`, as its routes
/// say. Nothing is sent.
pub fn route_from(to: Ipv4Addr) -> Option<Ipv4Addr> {
    let socket = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0)).ok()?;
    socket.connect((to, 9)).ok()?;
    match socket.local_addr().ok()?.ip() {
        IpAddr::V4(ip) if !ip.is_unspecified() => Some(ip),
        _ => None,
    }
}

/// An address for this computer in the network of `robot`, taken to be
/// 255.255.255.0 wide: the robot's, ending in 99, or 98 if that is the robot.
pub fn suggest(robot: Ipv4Addr) -> Ipv4Addr {
    let [a, b, c, d] = robot.octets();
    Ipv4Addr::new(a, b, c, if d == 99 { 98 } else { 99 })
}

/// The other addresses of the 255.255.255.0 wide network around `own`, to
/// search for robots: 253 of them.
pub fn neighbours(own: Ipv4Addr) -> Vec<Ipv4Addr> {
    let [a, b, c, _] = own.octets();
    (1..=254)
        .map(|d| Ipv4Addr::new(a, b, c, d))
        .filter(|ip| *ip != own)
        .collect()
}

/// The robot's IPv4 address, from an address or a name.
pub fn resolve(host: &str) -> Option<Ipv4Addr> {
    let mut all = (host.trim(), 0).to_socket_addrs().ok()?;
    all.find_map(|a| match a.ip() {
        IpAddr::V4(ip) => Some(ip),
        IpAddr::V6(_) => None,
    })
}

/// How a robot answered a TCP connection.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Knock {
    Open,
    /// It answers, but nothing waits on the port.
    Refused,
    /// Nothing answered in time.
    Silent,
    /// The network cannot get there, and why.
    Failed(String),
}

/// Tries a TCP connection to `to`, and closes it at once.
pub fn knock(to: SocketAddr, wait: Duration) -> Knock {
    match TcpStream::connect_timeout(&to, wait) {
        Ok(_) => Knock::Open,
        Err(e) => match e.kind() {
            ErrorKind::ConnectionRefused => Knock::Refused,
            ErrorKind::TimedOut | ErrorKind::WouldBlock => Knock::Silent,
            _ => Knock::Failed(e.to_string()),
        },
    }
}

/// The hosts of `hosts` where port `port` is open, a few at a time. Stops
/// early when `stop` is set, and counts the hosts tried in `tried`.
pub fn sweep(
    hosts: &[Ipv4Addr],
    port: u16,
    wait: Duration,
    stop: &AtomicBool,
    tried: &AtomicUsize,
) -> Vec<Ipv4Addr> {
    let next = AtomicUsize::new(0);
    let found = Mutex::new(Vec::new());
    std::thread::scope(|s| {
        for _ in 0..KNOCKERS.min(hosts.len()) {
            s.spawn(|| {
                while !stop.load(Ordering::Relaxed) {
                    let Some(&host) = hosts.get(next.fetch_add(1, Ordering::Relaxed)) else {
                        break;
                    };
                    let to = SocketAddr::from((host, port));
                    if TcpStream::connect_timeout(&to, wait).is_ok() {
                        crate::lock(&found).push(host);
                    }
                    tried.fetch_add(1, Ordering::Relaxed);
                }
            });
        }
    });
    let mut found = found.into_inner().unwrap_or_else(PoisonError::into_inner);
    found.sort();
    found
}

/// The first line of the dashboard server of a Universal Robots controller,
/// such as "Connected: Universal Robots Dashboard Server".
pub fn ur_dashboard(robot: Ipv4Addr, wait: Duration) -> Option<String> {
    let to = SocketAddr::from((robot, UR_DASHBOARD));
    let stream = TcpStream::connect_timeout(&to, wait).ok()?;
    stream.set_read_timeout(Some(wait)).ok()?;
    let mut line = String::new();
    // Something else on that port might never end its line.
    BufReader::new(stream.take(256)).read_line(&mut line).ok()?;
    Some(line.trim().to_owned())
}

/// Opens a Zenoh session to `endpoint` and closes it again: it works when a
/// Zenoh bridge or router answers there.
pub fn zenoh_answers(endpoint: &str, wait: Duration) -> anyhow::Result<()> {
    let mut config = zenoh::Config::default();
    let millis = wait.as_millis().to_string();
    let endpoints = format!("[{endpoint:?}]");
    let settings = [
        // A client gives up when it cannot connect, where a peer would wait.
        ("mode", "\"client\""),
        ("connect/endpoints", endpoints.as_str()),
        ("scouting/multicast/enabled", "false"),
        ("transport/unicast/open_timeout", millis.as_str()),
    ];
    for (key, value) in settings {
        config
            .insert_json5(key, value)
            .map_err(|e| anyhow!("{e}"))?;
    }
    let session = zenoh::open(config).wait().map_err(|e| anyhow!("{e}"))?;
    let _ = session.close().wait();
    Ok(())
}

/// The addresses where Zenoh bridges and routers answer a search on the
/// local network, through the adapter with the address `on`, or any.
pub fn scout(
    on: Option<Ipv4Addr>,
    wait: Duration,
    stop: &AtomicBool,
) -> anyhow::Result<Vec<String>> {
    let mut config = zenoh::Config::default();
    if let Some(ip) = on {
        let value = format!("\"{ip}\"");
        config
            .insert_json5("scouting/multicast/interface", &value)
            .map_err(|e| anyhow!("{e}"))?;
    }
    let heard = Arc::new(Mutex::new(Vec::new()));
    let into = heard.clone();
    let scout = zenoh::scout(WhatAmI::Peer | WhatAmI::Router, config)
        .callback(move |hello| {
            let mut heard = crate::lock(&into);
            for locator in hello.locators() {
                let locator = locator.to_string();
                if !heard.contains(&locator) {
                    heard.push(locator);
                }
            }
        })
        .wait()
        .map_err(|e| anyhow!("{e}"))?;
    let start = Instant::now();
    while start.elapsed() < wait && !stop.load(Ordering::Relaxed) {
        std::thread::sleep(Duration::from_millis(100));
    }
    scout.stop();
    let heard = crate::lock(&heard).clone();
    Ok(heard)
}

/// Waits on the UDP port of `on` for a while, and tells from where MAVLink
/// arrived. Fails when another program waits on that port.
pub fn hear_mavlink(
    on: SocketAddr,
    wait: Duration,
    stop: &AtomicBool,
) -> std::io::Result<Vec<SocketAddr>> {
    let socket = UdpSocket::bind(on)?;
    socket.set_read_timeout(Some(Duration::from_millis(200)))?;
    let mut from = Vec::new();
    let mut buffer = [0u8; 300];
    let start = Instant::now();
    while start.elapsed() < wait && !stop.load(Ordering::Relaxed) {
        // MAVLink 2 and 1 messages begin with these.
        if let Ok((n, sender)) = socket.recv_from(&mut buffer)
            && n > 0
            && matches!(buffer[0], 0xFD | 0xFE)
            && !from.contains(&sender)
        {
            from.push(sender);
        }
    }
    Ok(from)
}

/// The fields of an address that the Connect page shows.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Parts {
    /// The robot's IP address or name. Empty: search the local network.
    /// MAVLink waits for the drone, and needs it only to call it.
    pub host: String,
    /// None for robots with fixed ports, such as Universal Robots.
    pub port: Option<u16>,
    /// MAVLink: send to the drone, instead of waiting for it to send.
    pub call: bool,
}

/// A host and the port after it, if there is one: "192.168.1.20:7447", or
/// "[::1]:7447".
fn split_port(text: &str) -> (&str, Option<u16>) {
    if let Some(rest) = text.strip_prefix('[')
        && let Some((host, tail)) = rest.split_once(']')
    {
        let port = tail.strip_prefix(':').and_then(|p| p.parse().ok());
        return (host, port);
    }
    match text.rsplit_once(':') {
        Some((host, port)) if !host.contains(':') => match port.parse() {
            Ok(port) => (host, Some(port)),
            Err(_) => (text, None),
        },
        _ => (text, None),
    }
}

impl Parts {
    /// The fields of `address`, and whether they say all of it. When not, the
    /// address has more, such as Zenoh's options, and is used as it is.
    pub fn read(connection: Connection, address: &str) -> (Self, bool) {
        let address = address.trim();
        let mut parts = Parts {
            port: connection.port(),
            ..Parts::default()
        };
        let rest = match connection {
            Connection::Ur => {
                parts.host = address.to_owned();
                return (parts, true);
            }
            Connection::Mavlink => match address.split_once(':') {
                Some(("udpout", rest)) => {
                    parts.call = true;
                    rest
                }
                Some(("udpin", rest)) => rest,
                _ => address,
            },
            Connection::Json => address,
            Connection::Ros2
            | Connection::Unitree
            | Connection::UnitreeG1
            | Connection::UnitreeH1 => address.strip_prefix("tcp/").unwrap_or(address),
        };
        let (host, port) = split_port(rest);
        // Waiting needs no address of the drone.
        if connection != Connection::Mavlink || parts.call {
            parts.host = host.to_owned();
        }
        parts.port = port.or(parts.port);
        let exact = address.is_empty() || parts.address(connection) == address;
        (parts, exact)
    }

    /// The whole address, as the robot file's settings keep it.
    pub fn address(&self, connection: Connection) -> String {
        let host = self.host.trim();
        let port = self.port.or(connection.port()).unwrap_or_default();
        let host = if host.contains(':') {
            format!("[{host}]")
        } else {
            host.to_owned()
        };
        match connection {
            Connection::Ur => host,
            Connection::Mavlink if self.call => format!("udpout:{host}:{port}"),
            Connection::Mavlink => format!("udpin:0.0.0.0:{port}"),
            _ if host.is_empty() => host,
            Connection::Json => format!("{host}:{port}"),
            Connection::Ros2
            | Connection::Unitree
            | Connection::UnitreeG1
            | Connection::UnitreeH1 => format!("tcp/{host}:{port}"),
        }
    }
}

/// `address`, made to send from the adapter's address `from`, where the
/// connection can: Zenoh's TCP, and MAVLink calling the drone. Others are
/// left as they are, and so are addresses with options already, and robots
/// known by name, which could be IPv6.
pub fn with_adapter(connection: Connection, address: &str, from: Ipv4Addr) -> String {
    let address = address.trim();
    let (parts, _) = Parts::read(connection, address);
    let numeric = parts.host.parse::<Ipv4Addr>().is_ok();
    if !numeric || address.contains('#') {
        return address.to_owned();
    }
    let zenoh = !matches!(
        connection,
        Connection::Mavlink | Connection::Ur | Connection::Json
    );
    match connection {
        Connection::Mavlink if parts.call => format!("{address}#bind={from}"),
        _ if zenoh && address.starts_with("tcp/") => format!("{address}#bind={from}:0"),
        _ => address.to_owned(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ALL: [Connection; 7] = [
        Connection::Ros2,
        Connection::Mavlink,
        Connection::Ur,
        Connection::Unitree,
        Connection::UnitreeG1,
        Connection::UnitreeH1,
        Connection::Json,
    ];

    fn ip(text: &str) -> Ipv4Addr {
        text.parse().unwrap()
    }

    #[test]
    fn default_ports_come_from_the_examples() {
        for connection in ALL {
            let (parts, exact) = Parts::read(connection, connection.example());
            assert!(exact, "{connection:?}");
            assert_eq!(parts.port, connection.port(), "{connection:?}");
        }
        assert_eq!(Connection::Ros2.port(), Some(7447));
        assert_eq!(Connection::Unitree.port(), Some(7447));
        assert_eq!(Connection::Mavlink.port(), Some(14540));
        assert_eq!(Connection::Json.port(), Some(9000));
        assert_eq!(Connection::Ur.port(), None);
        assert_eq!(UR_PORTS, [30004, 30002]);
    }

    #[test]
    fn addresses_are_built_and_read_back() {
        let cases = [
            (Connection::Ros2, "tcp/192.168.1.20:7447"),
            (Connection::UnitreeG1, "tcp/192.168.123.18:7448"),
            (Connection::Mavlink, "udpin:0.0.0.0:14550"),
            (Connection::Mavlink, "udpout:192.168.1.20:14540"),
            (Connection::Json, "robot.local:9000"),
            (Connection::Json, "[::1]:9000"),
            (Connection::Ur, "192.168.1.20"),
        ];
        for (connection, address) in cases {
            let (parts, exact) = Parts::read(connection, address);
            assert!(exact, "{address}");
            assert_eq!(parts.address(connection), address);
        }
        let drone = Parts {
            host: "192.168.1.20".into(),
            port: Some(14540),
            call: true,
        };
        let built = drone.address(Connection::Mavlink);
        assert_eq!(built, "udpout:192.168.1.20:14540");
        let waits = Parts {
            port: Some(14550),
            ..Parts::default()
        };
        let built = waits.address(Connection::Mavlink);
        assert_eq!(built, "udpin:0.0.0.0:14550");
        let unitree = Parts {
            host: "192.168.123.18".into(),
            port: Some(7448),
            call: false,
        };
        let address = "tcp/192.168.123.18:7448";
        assert_eq!(Parts::read(Connection::UnitreeG1, address).0, unitree);
        let ur = Parts::read(Connection::Ur, "192.168.1.20").0;
        assert_eq!((ur.host.as_str(), ur.port), ("192.168.1.20", None));
    }

    #[test]
    fn empty_and_typed_addresses_still_work() {
        // Empty: search the local network, as before.
        let (parts, exact) = Parts::read(Connection::Ros2, "");
        assert!(exact && parts.host.is_empty());
        assert_eq!(parts.address(Connection::Ros2), "");
        // Addresses with more than the fields show are kept as typed.
        let typed = [
            (Connection::Ros2, "tcp/192.168.1.20:7447#iface=eth0"),
            (Connection::Ros2, "udp/192.168.1.20:7447"),
            (Connection::Mavlink, "udpin:192.168.1.5:14540"),
            (Connection::Json, "192.168.1.20"),
        ];
        for (connection, address) in typed {
            assert!(!Parts::read(connection, address).1, "{address}");
        }
    }

    #[test]
    fn the_adapter_is_bound_where_it_can_be() {
        let from = ip("192.168.1.5");
        let address = "tcp/192.168.1.20:7447";
        let zenoh = with_adapter(Connection::Ros2, address, from);
        assert_eq!(zenoh, "tcp/192.168.1.20:7447#bind=192.168.1.5:0");
        let address = "udpout:192.168.1.20:14540";
        let drone = with_adapter(Connection::Mavlink, address, from);
        assert_eq!(drone, "udpout:192.168.1.20:14540#bind=192.168.1.5");
        let kept = [
            (Connection::Mavlink, "udpin:0.0.0.0:14540"),
            (Connection::Ur, "192.168.1.20"),
            (Connection::Ros2, "tcp/robot.local:7447"),
            (Connection::Ros2, "tcp/192.168.1.20:7447#iface=eth0"),
            (Connection::Ros2, ""),
        ];
        for (connection, address) in kept {
            assert_eq!(with_adapter(connection, address, from), address);
        }
    }

    #[test]
    fn adapters_are_matched_by_their_network() {
        let (home, robot) = (ip("192.168.123.99"), ip("192.168.123.161"));
        assert!(same_subnet(home, robot, 24));
        assert!(!same_subnet(ip("192.168.1.5"), robot, 24));
        assert!(same_subnet(ip("10.1.2.3"), ip("10.200.0.1"), 8));
        assert!(same_subnet(ip("10.0.0.1"), ip("172.16.0.1"), 0));
        assert!(!same_subnet(ip("10.0.0.1"), ip("10.0.0.2"), 32));
        let ips = vec![(ip("192.168.1.5"), 24), (home, 24)];
        let wifi = Adapter::new("wlan0".into(), ips);
        assert_eq!(wifi.label, "Wi-Fi (wlan0) 192.168.1.5/24 +1");
        assert_eq!(wifi.address_near(robot), Some(home));
        assert_eq!(wifi.address_for(Some(robot)), Some(home));
        assert_eq!(wifi.address_near(ip("10.0.0.1")), None);
        assert_eq!(wifi.address_for(None), Some(ip("192.168.1.5")));
        assert_eq!(kind("enp3s0"), "Ethernet");
        assert_eq!(kind("enx00e04c680001"), "USB");
        assert_eq!(kind("docker0"), "Virtual");
        assert_eq!(kind("en0"), "Network");
        assert_eq!(kind("Wi-Fi 2"), "Wi-Fi");
        assert_eq!(kind("vEthernet (WSL)"), "Virtual");
        let wifi = Adapter::new("Wi-Fi".into(), vec![(Ipv4Addr::new(192, 168, 1, 5), 24)]);
        assert_eq!(wifi.label, "Wi-Fi 192.168.1.5/24");
    }

    #[test]
    fn the_search_tries_the_others_of_the_network() {
        let own = ip("192.168.123.99");
        let plan = neighbours(own);
        assert_eq!(plan.len(), 253);
        assert!(!plan.contains(&own));
        assert_eq!(plan.first(), Some(&ip("192.168.123.1")));
        assert_eq!(plan.last(), Some(&ip("192.168.123.254")));
        assert_eq!(suggest(ip("192.168.123.161")), own);
        assert_eq!(suggest(own), ip("192.168.123.98"));
    }

    #[test]
    fn a_search_can_be_stopped() {
        let stop = AtomicBool::new(true);
        let tried = AtomicUsize::new(0);
        let hosts = neighbours(ip("192.0.2.1"));
        let wait = Duration::from_millis(10);
        assert!(sweep(&hosts, 7447, wait, &stop, &tried).is_empty());
        assert_eq!(tried.load(Ordering::Relaxed), 0);
    }
}
