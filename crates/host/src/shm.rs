use std::ffi::CString;
use std::fs::File;
use std::ops::{Deref, DerefMut};
use std::os::fd::FromRawFd;
use std::time::Duration;

use memmap2::MmapMut;

use lucy_embedded_firmware_core::data::{SharedTable, ShmHeader};

const RETRY_PERIOD: Duration = Duration::from_millis(200);

pub fn node_name() -> String {
    std::env::args()
        .nth(1)
        .or_else(|| std::env::var("LUCY_NODE_NAME").ok())
        .filter(|n| !n.is_empty())
        .unwrap_or_else(|| "lucy".to_string())
}

/// POSIX shm name of a ros2_control node: `/<node>.domain<ROS_DOMAIN_ID>`.
///
/// The domain keeps robots on separate ROS domains of one host on separate segments.
/// ROS_DOMAIN_ID unset or not a plain number counts as 0. lucy_ros2_control creates the
/// segment under the same name (`lucy_shm_name` in shared_memory_channel.cpp): keep both
/// in step.
pub fn shm_name(node: &str) -> String {
    shm_name_in_domain(node, std::env::var("ROS_DOMAIN_ID").ok().as_deref())
}

fn shm_name_in_domain(node: &str, domain: Option<&str>) -> String {
    let domain = domain
        .filter(|d| !d.is_empty() && d.bytes().all(|b| b.is_ascii_digit()))
        .and_then(|d| d.parse::<u32>().ok())
        .unwrap_or(0);
    format!("/{}.domain{domain}", node.trim_start_matches('/'))
}

pub struct Shm {
    table: SharedTable,
    _map: MmapMut,
}

impl Shm {
    pub fn attach(node: &str) -> Self {
        let mut link = ShmLink::new(node);
        loop {
            if let Some(shm) = link.try_attach() {
                return shm;
            }
            std::thread::sleep(RETRY_PERIOD);
        }
    }
}

pub struct ShmLink {
    name: String,
    c_name: CString,
    last_error: String,
}

impl ShmLink {
    pub fn new(node: &str) -> Self {
        let name = shm_name(node);
        let c_name = CString::new(name.as_str()).expect("shm name contains a NUL byte");
        Self {
            name,
            c_name,
            last_error: String::new(),
        }
    }

    pub fn try_attach(&mut self) -> Option<Shm> {
        let name = &self.name;
        match try_attach(name, &self.c_name) {
            Ok(shm) => {
                println!("Attached to shared memory {name}");
                Some(shm)
            }
            Err(error) => {
                if error != self.last_error {
                    eprintln!(
                        "Waiting for shared memory {name} from the ROS 2 hardware interface: {error}"
                    );
                    self.last_error = error;
                }
                None
            }
        }
    }
}

fn try_attach(name: &str, c_name: &CString) -> Result<Shm, String> {
    let fd = unsafe { libc::shm_open(c_name.as_ptr(), libc::O_RDWR, 0) };
    if fd == -1 {
        return Err(std::io::Error::last_os_error().to_string());
    }
    let file = unsafe { File::from_raw_fd(fd) };

    let len = file.metadata().map_err(|e| e.to_string())?.len() as usize;
    if len < size_of::<ShmHeader>() {
        return Err(format!("{name} is {len} bytes, not initialized yet"));
    }

    let mut map = unsafe { MmapMut::map_mut(&file) }.map_err(|e| e.to_string())?;
    let table =
        unsafe { SharedTable::from_raw(map.as_mut_ptr(), map.len()) }.map_err(str::to_string)?;

    Ok(Shm { table, _map: map })
}

impl Deref for Shm {
    type Target = SharedTable;

    fn deref(&self) -> &SharedTable {
        &self.table
    }
}

impl DerefMut for Shm {
    fn deref_mut(&mut self) -> &mut SharedTable {
        &mut self.table
    }
}

#[cfg(test)]
mod tests {
    use std::ffi::CString;

    use lucy_embedded_firmware_core::data::ShmHeader;

    use super::{ShmLink, shm_name, shm_name_in_domain};

    struct Segment(CString);

    impl Segment {
        fn create(node: &str) -> Self {
            let name = CString::new(shm_name(node)).unwrap();
            let fd = unsafe { libc::shm_open(name.as_ptr(), libc::O_CREAT | libc::O_RDWR, 0o600) };
            assert_ne!(fd, -1, "{}", std::io::Error::last_os_error());
            let size = ShmHeader::size_for(0) as libc::off_t;
            assert_eq!(unsafe { libc::ftruncate(fd, size) }, 0);
            unsafe { libc::close(fd) };
            Self(name)
        }
    }

    impl Drop for Segment {
        fn drop(&mut self) {
            unsafe { libc::shm_unlink(self.0.as_ptr()) };
        }
    }

    fn test_node(case: &str) -> String {
        format!("lt{}{case}", std::process::id())
    }

    #[test]
    fn missing_segment_is_not_attached() {
        let mut link = ShmLink::new(&test_node("m"));
        assert!(link.try_attach().is_none());
        assert!(link.try_attach().is_none());
    }

    #[test]
    fn segment_created_later_gets_attached() {
        let node = test_node("c");
        let mut link = ShmLink::new(&node);
        assert!(link.try_attach().is_none());
        let _segment = Segment::create(&node);
        assert!(link.try_attach().is_some());
    }

    // lucy_ros2_control's test_shared_memory_channel.cpp (LucyShmName) checks the same cases.
    #[test]
    fn name_carries_the_ros_domain() {
        assert_eq!(shm_name_in_domain("so_arm", Some("3")), "/so_arm.domain3");
        assert_eq!(shm_name_in_domain("/so_arm", Some("3")), "/so_arm.domain3");
        assert_eq!(shm_name_in_domain("so_arm", Some("07")), "/so_arm.domain7");
    }

    #[test]
    fn missing_or_invalid_domain_is_zero() {
        for domain in [
            None,
            Some(""),
            Some("abc"),
            Some("3x"),
            Some("-1"),
            Some("+3"),
        ] {
            assert_eq!(
                shm_name_in_domain("so_arm", domain),
                "/so_arm.domain0",
                "{domain:?}"
            );
        }
    }
}
