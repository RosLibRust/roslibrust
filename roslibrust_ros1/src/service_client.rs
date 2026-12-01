use crate::{
    names::Name,
    tcpros::{establish_connection, ConnectionHeader},
};
use abort_on_drop::ChildTask;
use bytes::Bytes;
use roslibrust_common::{DynamicMessage, DynamicService, Error, RosServiceType, ServiceDescriptor};
use std::{marker::PhantomData, sync::Arc};
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt},
    net::TcpStream,
    sync::{
        mpsc::{self, UnboundedReceiver},
        oneshot,
    },
};

use super::tcpros;

pub type CallServiceRequest = (Vec<u8>, oneshot::Sender<CallServiceResponse>);
pub type CallServiceResponse = roslibrust_common::Result<Bytes>;

// Note: ServiceClient is clone, and this is expressly different behavior than calling .service_client() twice on NodeHandle
// clonning a ServiceClient does not create a new connection to the service, but instead creates a second handle to the
// same underlying service client.
#[derive(Clone)]
pub struct ServiceClient<T: RosServiceType> {
    service_name: Name,
    sender: mpsc::UnboundedSender<CallServiceRequest>,
    _phantom: PhantomData<T>,
    // A given copy of a service client is actually just a handle to an underlying actor
    // When the last ServiceClient is dropped this will shut down the underlying actor and TCP connection
    _link: Arc<ServiceClientLink>,
}

impl<T: RosServiceType> ServiceClient<T> {
    pub(crate) fn new(
        service_name: &Name,
        sender: mpsc::UnboundedSender<CallServiceRequest>,
        link: ServiceClientLink,
    ) -> ServiceClient<T> {
        Self {
            service_name: service_name.to_owned(),
            sender,
            _phantom: PhantomData,
            _link: Arc::new(link),
        }
    }

    pub fn service_name(&self) -> &Name {
        &self.service_name
    }

    pub async fn call(&self, request: &T::Request) -> std::result::Result<T::Response, Error> {
        let request_payload = roslibrust_serde_rosmsg::to_vec(request)
            .map_err(|err| Error::SerializationError(err.to_string()))?;
        let (response_tx, response_rx) = oneshot::channel();

        self.sender
            .send((request_payload, response_tx))
            .map_err(|_err| Error::Disconnected)?;

        match response_rx.await {
            Ok(Ok(result_payload)) => {
                log::trace!(
                    "Service client for {} got response: {:?}",
                    self.service_name,
                    result_payload
                );
                let response: T::Response = roslibrust_serde_rosmsg::from_slice(&result_payload)
                    .map_err(|err| Error::SerializationError(err.to_string()))?;
                Ok(response)
            }
            Ok(Err(err)) => Err(err),
            Err(_err) => Err(Error::Disconnected),
        }
    }
}

pub struct ServiceClientLink {
    call_sender: mpsc::UnboundedSender<CallServiceRequest>,
    _actor_task: ChildTask<()>,
}

/// A persistent ROS1 service client using runtime-selected request and response types.
pub struct DynamicServiceClient {
    sender: mpsc::UnboundedSender<CallServiceRequest>,
    descriptor: &'static ServiceDescriptor,
    _link: Arc<ServiceClientLink>,
}

impl DynamicServiceClient {
    pub(crate) fn new(
        sender: mpsc::UnboundedSender<CallServiceRequest>,
        link: ServiceClientLink,
        descriptor: &'static ServiceDescriptor,
    ) -> Self {
        Self {
            sender,
            descriptor,
            _link: Arc::new(link),
        }
    }
}

impl DynamicService for DynamicServiceClient {
    fn descriptor(&self) -> &'static ServiceDescriptor {
        self.descriptor
    }

    async fn call(&self, request: &DynamicMessage) -> roslibrust_common::Result<DynamicMessage> {
        if !self
            .descriptor
            .request
            .is_compatible_with(request.descriptor())
        {
            return Err(Error::SerializationError(format!(
                "incompatible request schema: service {} expects {}, but message declares {}",
                self.descriptor.ros_service_name,
                self.descriptor.request.ros_type_name,
                request.descriptor().ros_type_name
            )));
        }
        let request_payload = crate::serialize_framed_dynamic_message(request)
            .map_err(|error| Error::SerializationError(error.to_string()))?;
        let (response_tx, response_rx) = oneshot::channel();
        self.sender
            .send((request_payload, response_tx))
            .map_err(|_| Error::Disconnected)?;
        let response = response_rx.await.map_err(|_| Error::Disconnected)??;
        crate::deserialize_framed_dynamic_message(self.descriptor.response, &response)
            .map_err(|error| Error::SerializationError(error.to_string()))
    }
}

impl ServiceClientLink {
    pub async fn new(
        node_name: &Name,
        service_name: &str,
        service_type: &str,
        service_uri: &str,
        srv_definition: &str,
        md5sum: &str,
    ) -> roslibrust_common::Result<Self> {
        let header = ConnectionHeader {
            caller_id: node_name.to_string(),
            latching: false,
            msg_definition: srv_definition.to_owned(),
            md5sum: Some(md5sum.to_owned()),
            // Note: using "topic" indicates a subscription
            // using "service" indicates a service client
            topic: None,
            service: Some(service_name.to_owned()),
            topic_type: service_type.to_owned(),
            tcp_nodelay: false,
            // We do want a persistent connection to our service clients
            persistent: Some(true),
        };

        let (call_tx, call_rx) = mpsc::unbounded_channel::<CallServiceRequest>();

        let stream = establish_connection(node_name, service_name, service_uri, header).await.map_err(|err| {
            log::error!("Failed to establish connection to service URI {service_uri} for service {service_name}: {err}");
            Error::from(err)
        })?;

        let actor_context = Self::actor_context(stream, service_name.to_owned(), call_rx);

        let handle = tokio::spawn(actor_context);

        Ok(Self {
            call_sender: call_tx,
            _actor_task: handle.into(),
        })
    }

    pub fn get_sender(&self) -> mpsc::UnboundedSender<CallServiceRequest> {
        self.call_sender.clone()
    }

    async fn actor_context(
        mut stream: TcpStream,
        service_name: String,
        mut call_rx: UnboundedReceiver<CallServiceRequest>,
    ) {
        // Listen on a receiver for calls to forward to the service
        while let Some(request) = call_rx.recv().await {
            Self::handle_service_call(&mut stream, &service_name, request).await
        }
    }

    /// Infallible version of handle_service_call that regardless of what occurs
    /// Sends the response back on the response channel, delegates work to handle_service_call_fallible
    async fn handle_service_call(
        stream: &mut TcpStream,
        service_name: &str,
        (request, response_sender): CallServiceRequest,
    ) {
        let response = Self::handle_service_call_fallible(stream, request).await;
        let response: roslibrust_common::Result<Bytes> = response.map_err(|err| {
            log::error!(
                "Failed to send and receive service call for service {service_name}: {err:?}"
            );
            Error::from(err)
        });
        let send_result = response_sender.send(response);
        if let Err(_err) = send_result {
            log::error!("Failed to send service call result back to handle for service {service_name}, channel closed");
        }
    }

    /// Helper function for calling a service
    /// Send the raw bytes of the request out
    /// Receives the full raw bytes of the response and returns them if nothing goes wrong
    async fn handle_service_call_fallible(
        stream: &mut TcpStream,
        request: Vec<u8>,
    ) -> Result<Bytes, std::io::Error> {
        // Send the bytes of the request to the service
        stream.write_all(&request).await?;

        // Service calls magically have an extra byte in the TCPROS spec that indicates success/failure
        let mut success_byte = [0u8; 1];
        let _success_byte_read = stream.read_exact(&mut success_byte).await?;
        if success_byte[0] != 1 && success_byte[0] != 0 {
            log::error!(
                "Invalid service call success byte {}, value should be 1 or 0",
                success_byte[0]
            );
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                "Invalid service call success byte",
            ));
        }
        let success = success_byte[0] == 1;

        if success {
            // Parse length of the payload body
            let body = tcpros::receive_body(stream).await?;
            Ok(body)
        } else {
            let error_body = tcpros::receive_body(stream).await?;
            let err_msg = decode_service_error(&error_body)?;
            // TODO probably specific error type for this
            Err(std::io::Error::other(format!(
                "Failure response from service server: {err_msg}"
            )))
        }
    }
}

fn decode_service_error(body: &[u8]) -> std::io::Result<String> {
    // The body is a length-prefixed string without an outer ROS message length.
    // ROS Noetic's rospy encodes the error string as UTF-8 on Python 3.
    // https://github.com/ros/ros_comm/blob/noetic-devel/clients/rospy/src/rospy/impl/tcpros_service.py#L612-L621
    let len = u32::try_from(body.len())
        .map_err(|err| std::io::Error::new(std::io::ErrorKind::InvalidData, err))?;
    roslibrust_serde_rosmsg::from_slice_known_length(body, len).map_err(|err| {
        log::error!("Failed to parse service call error message: {err}");
        std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            "Failed to parse service call error message",
        )
    })
}

#[cfg(test)]
mod tests {
    use super::decode_service_error;

    #[test]
    fn tcpros_service_failure_preserves_error_text() {
        assert_eq!(
            decode_service_error(b"\x05\0\0\0caf\xc3\xa9").unwrap(),
            "café"
        );
        assert_eq!(decode_service_error(b"\0\0\0\0").unwrap(), "");
    }

    #[test]
    fn tcpros_service_failure_rejects_truncated_error_text() {
        let error = decode_service_error(b"\x02\0\0\0a").unwrap_err();
        assert_eq!(error.kind(), std::io::ErrorKind::InvalidData);
    }
}

#[cfg(test)]
mod schema_tests {
    use super::*;
    use roslibrust_common::{MessageDescriptor, RosMessageType};
    use roslibrust_test::ros1::std_srvs;

    #[tokio::test]
    async fn dynamic_service_rejects_same_name_different_schema_before_sending() {
        let descriptor = &std_srvs::SetBool::DESCRIPTION;
        let request_descriptor = descriptor.request;
        let changed = Box::leak(Box::new(
            MessageDescriptor::new::<std_srvs::SetBoolRequest>(
                request_descriptor.ros_type_name,
                roslibrust_test::ros1::std_msgs::Int32::DESCRIPTION.md5sum,
                request_descriptor.definition,
                request_descriptor.ros2_type_name,
                request_descriptor.ros2_hash,
            ),
        ));
        let request = changed
            .message_from(&std_srvs::SetBoolRequest { data: true })
            .unwrap();
        let (sender, mut receiver) = mpsc::unbounded_channel();
        let link = ServiceClientLink {
            call_sender: sender.clone(),
            _actor_task: tokio::spawn(std::future::pending::<()>()).into(),
        };
        let client = DynamicServiceClient::new(sender, link, descriptor);
        let error = tokio::time::timeout(std::time::Duration::from_secs(5), client.call(&request))
            .await
            .expect("schema mismatch must be rejected before waiting for a response")
            .unwrap_err();
        assert!(error.to_string().contains("incompatible request schema"));
        assert!(matches!(
            receiver.try_recv(),
            Err(mpsc::error::TryRecvError::Empty)
        ));
    }
}
